/*
    VeMUlator - A Dreamcast Visual Memory Unit emulator for libretro
    Copyright (C) 2018  Mahmoud Jaoune

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <streams/file_stream.h>
#include <time/rtime.h>

#include <libretro.h>
#include "vmu.h"

#ifdef _WIN32
#define RETRO_PATH_SEPARATOR '\\'
#else
#define RETRO_PATH_SEPARATOR '/'
#endif

/* Forward declarations */
extern "C" {
   RFILE* rfopen(const char *path, const char *mode);
   int64_t rfseek(RFILE* stream, int64_t offset, int origin);
   int64_t rftell(RFILE* stream);
   int rfgetc(RFILE* stream);
   int rfclose(RFILE* stream);
}

retro_environment_t environment_cb;
retro_video_refresh_t video_cb;
retro_audio_sample_t audio_cb;
retro_audio_sample_batch_t audio_batch_cb;
retro_input_poll_t input_poll_cb;
retro_input_state_t input_state_cb;
static void fallback_log(enum retro_log_level level, const char *fmt, ...) { }

static retro_log_printf_t log_cb = fallback_log;

struct retro_variable options[6] = {
   {"enable_flash_write", "Enable flash write (.bin, requires restart); enabled|disabled"},
   {"bios", "BIOS (requires restart); auto|american|japanese|disabled"},
   {"serial_link", "Serial link to another VMU; enabled|disabled"},
   {"icon_row", "Icons (requires restart); drawn|led|disabled"},
   {"clock", "Clock at power-on (requires restart); system|fixed"},
   { NULL, NULL }
};

/* Where the four icons go: into a strip under the picture, or to the frontend
   as LEDs 0 to 3 (file, game, clock, flash) so it can draw its own. Drawing
   the strip makes the frame taller than 48x32, so this is read once, when the
   geometry is settled, and not changed under the frontend. */
static bool iconRow = true;
static bool iconLeds;

static retro_set_led_state_t set_led_state_cb;
/* What each LED was last set to, or -1 before the first. */
static int ledState[ICON_COUNT] = { -1, -1, -1, -1 };

static unsigned screenHeight(void)
{
   return iconRow ? SCREEN_HEIGHT_ICONS : SCREEN_HEIGHT;
}

static void setLed(int led, int state)
{
   if(ledState[led] == state)
      return;
   ledState[led] = state;
   set_led_state_cb(led, state);
}

static void readIconOption(void)
{
   struct retro_variable var = {0};
   struct retro_led_interface led = {0};

   iconRow  = true;
   iconLeds = false;

   /* Anything else, the "enabled" of older builds included, is drawn. */
   var.key = "icon_row";
   if(!environment_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) || !var.value)
      return;

   if(!strcmp(var.value, "disabled"))
      iconRow = false;
   else if(!strcmp(var.value, "led"))
   {
      if(environment_cb(RETRO_ENVIRONMENT_GET_LED_INTERFACE, &led)
            && led.set_led_state)
      {
         set_led_state_cb = led.set_led_state;
         iconRow          = false;
         iconLeds         = true;
      }
      else
         log_cb(RETRO_LOG_WARN,
               "[VeMUlator] frontend has no LED interface, drawing the icons\n");
   }
}

static VMU *vmu;
static uint16_t *frameBuffer;
static byte *romData;
static size_t romSize;
static int romType;
static bool flashWrite;
static char romPath[4096];
static char biosPath[4096];

/* The cable to another VMU, hosted by the frontend through
   RETRO_ENVIRONMENT_GET_LINK_INTERFACE. A frontend that does not offer one
   leaves link_port NULL and the core runs exactly as it always has: a VMU with
   nothing in its socket. */
static struct retro_link_interface link_iface;
static retro_link_port_t          *link_port;

/* Ticks of emulated time, LINK_CLOCK_RATE a second.
 *
 * retro_run covers one 60th of a second, in which this core runs the CPU's
 * clock over 60, rounded down: 833 cycles on the 600kHz RC oscillator over 12,
 * 1666 over 6, and 45 or 91 on the 32768Hz quartz over 12 or 6. A tick is the
 * 60th of a second over the least common multiple of those, so every cycle of
 * every clock OCR can select is a whole number of ticks and a retro_run is
 * always LINK_SPAN of them, whichever clock the guest picks. */
#define LINK_SPAN       974610u
#define LINK_CLOCK_RATE ((uint64_t)LINK_SPAN * FPS)

/* How far ahead of itself this core promises not to originate a transfer:
   a 128th of a frame, about six cycles of the 50kHz clock. A byte is answered
   at its landing, and the answer lands at most two horizons after the byte
   left, which has to be inside the wait serial.cpp gives a reply: four byte
   times, 64 cycles at the fastest SBR. */
#define LINK_HORIZON (LINK_SPAN / 128)

/* Peers whose protocol_id differs are never cabled to each other, which is
   what keeps this core off other machines' cables. */
#define LINK_PROTOCOL_ID RETRO_LINK_PROTOCOL_VMU_SIO

/* Bytes taken off the bus that have not landed yet. */
#define LINK_PENDING_MAX 64

struct link_pending
{
   uint64_t tick;
   byte     iface;
   byte     value;
};

/* Where the core stands on the link's clock (link_tick, past the last grant
   or frame end by up to a cycle), its promise, the tick of the last frame
   edge, the local tick last published, the latest grant, the part of a tick
   the last cycle left over, and what is waiting to land. All of it is in the
   save state. */
static uint64_t            link_tick;
static uint64_t            link_safe;
static uint64_t            link_edge;
static uint64_t            link_pos;
static uint64_t            link_grant = RETRO_LINK_UNBOUNDED;
static uint32_t            link_acc;
static struct link_pending link_pending_q[LINK_PENDING_MAX];
static unsigned            link_pending_count;

static const struct retro_link_port_info link_port_info = {
   0, LINK_PROTOCOL_ID, "Serial port", LINK_CLOCK_RATE, 2, 0, 0
};
static const struct retro_link_port_info *const link_port_list[] = {
   &link_port_info, NULL
};

/* Known dump names for the two VMU BIOS revisions, plus the plain names a
   user is likely to give them. The first one present in the system
   directory wins. */
static const char *bios_names_american[] = {
   "en1005-19991026-315-6208-05.bin",
   "vmu_bios_en.bin",
   "vmu_bios.bin",
   NULL
};

static const char *bios_names_japanese[] = {
   "jp1004-19980930-315-6208-01.bin",
   "vmu_bios_jp.bin",
   "vmu_bios.bin",
   NULL
};

/* Fills biosPath with the first BIOS the frontend's system directory holds,
   and hands it to the VMU. Returns false when the core should fall back to
   its HLE boot. */
static bool loadBIOS(void)
{
   const char *system_dir = NULL;
   const char **lists[2];
   unsigned l, i;
   struct retro_variable var = {0};

   biosPath[0] = '\0';

   var.key = "bios";
   if(environment_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) && var.value)
   {
      if(!strcmp(var.value, "disabled"))
         return false;
      if(!strcmp(var.value, "american"))
      {
         lists[0] = bios_names_american;
         lists[1] = NULL;
      }
      else if(!strcmp(var.value, "japanese"))
      {
         lists[0] = bios_names_japanese;
         lists[1] = NULL;
      }
      else
      {
         lists[0] = bios_names_american;
         lists[1] = bios_names_japanese;
      }
   }
   else
   {
      lists[0] = bios_names_american;
      lists[1] = bios_names_japanese;
   }

   if(!environment_cb(RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY, &system_dir)
         || !system_dir)
   {
      log_cb(RETRO_LOG_WARN, "[VeMUlator] no system directory, booting with HLE\n");
      return false;
   }

   for(l = 0; l < 2; l++)
   {
      if(!lists[l])
         break;

      for(i = 0; lists[l][i]; i++)
      {
         char path[4096];
         snprintf(path, sizeof(path), "%s%c%s",
               system_dir, RETRO_PATH_SEPARATOR, lists[l][i]);

         int status = vmu->loadBIOS(path);

         log_cb(RETRO_LOG_INFO, "[VeMUlator] BIOS %s: %s\n", path,
               status == 0 ? "loaded" :
               status == -1 ? "not found" : "not a usable image");

         if(status == 0)
         {
            strncpy(biosPath, path, sizeof(biosPath) - 1);
            biosPath[sizeof(biosPath) - 1] = '\0';
            return true;
         }
      }
   }

   log_cb(RETRO_LOG_WARN,
         "[VeMUlator] no BIOS in %s, booting with HLE\n", system_dir);

   return false;
}

/* Join the frontend's link bus, if it has one and the user wants it. */
static void linkAttach(void)
{
   struct retro_variable var = {0};

   link_port = NULL;

   var.key = "serial_link";
   if(environment_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var)
         && var.value && !strcmp(var.value, "disabled"))
      return;

   memset(&link_iface, 0, sizeof(link_iface));
   link_iface.interface_version = RETRO_LINK_INTERFACE_VERSION;
   link_iface.ports             = link_port_list;

   if(!environment_cb(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &link_iface)
         || link_iface.interface_version < 1)
   {
      log_cb(RETRO_LOG_INFO,
            "[VeMUlator] frontend hosts no link bus, serial port left empty\n");
      return;
   }

   link_port = link_iface.attach(0, LINK_PROTOCOL_ID, LINK_CLOCK_RATE);

   if(!link_port)
   {
      log_cb(RETRO_LOG_WARN, "[VeMUlator] could not attach to the link bus\n");
      return;
   }

   link_edge          = link_tick;
   link_pos           = link_tick;
   link_grant         = RETRO_LINK_UNBOUNDED;
   link_pending_count = 0;
   if(link_safe < link_tick)
      link_safe = link_tick;

   log_cb(RETRO_LOG_INFO, "[VeMUlator] attached to the link bus as \"%s\"\n",
         LINK_PROTOCOL_ID);
}

static void linkDetach(void)
{
   if(!link_port)
      return;

   link_iface.detach(link_port);
   link_port = NULL;
}

/* Hand the bus anything the VMU clocked out since the last look, stamped at
   the promise, or where the CPU is if that is later. */
static void linkPumpOutgoing(void)
{
   int  iface;
   byte value;

   while(vmu->serial->takeOutgoing(&iface, &value))
   {
      byte     payload[2];
      uint64_t stamp = link_tick > link_safe ? link_tick : link_safe;

      /* The cable crosses. Two VMUs clip together face to face, so one unit's
         connector is the mirror of the other's and SIO0 lands on the peer's
         SIO1. Both sides drive SO0/SCK0 and listen on SIO1, which only works
         because of that crossing -- wire it straight and both ends are
         talking into each other's outputs. */
      payload[0] = (byte)(iface ^ 1);
      payload[1] = value;

      link_iface.send_msg(link_port, stamp, RETRO_LINK_BROADCAST,
            payload, sizeof(payload));
   }
}

/* Take what the bus hands over: messages whose landing tick is below the
   grant. They wait in link_pending_q for the clock to reach that tick. The bus
   gives them in landing order, so the queue stays in it. */
static void linkDrainIncoming(void)
{
   uint64_t tick;
   unsigned from;
   byte     payload[8];
   size_t   len;

   while(link_pending_count < LINK_PENDING_MAX)
   {
      len = sizeof(payload);
      if(!link_iface.recv_msg(link_port, &tick, &from, payload, &len))
      {
         if(len == 0)
            break;
         /* Longer than any message of ours: drop it. */
         link_iface.recv_msg(link_port, NULL, NULL, NULL, NULL);
         continue;
      }

      if(len != 2)
         continue;

      link_pending_q[link_pending_count].tick  = tick;
      link_pending_q[link_pending_count].iface = payload[0];
      link_pending_q[link_pending_count].value = payload[1];
      link_pending_count++;
   }
}

/* Deliver every byte whose landing tick the clock has reached. */
static void linkApplyDue(void)
{
   unsigned n = 0, i;

   while(n < link_pending_count && link_pending_q[n].tick <= link_tick)
   {
      vmu->serial->deliver((int)link_pending_q[n].iface,
            link_pending_q[n].value);
      n++;
   }

   if(!n)
      return;

   for(i = n; i < link_pending_count; i++)
      link_pending_q[i - n] = link_pending_q[i];
   link_pending_count -= n;
}

/* Publish local and promise, ask for request, take the grant and drain. */
static void linkAdvance(uint64_t local, uint64_t request)
{
   uint32_t wake = RETRO_LINK_WAKE_NONE;
   uint64_t grant;

   if(link_safe < local)
      link_safe = local;
   if(request > link_safe)
      request = link_safe;
   if(request < local)
      request = local;
   link_pos = local;

   grant = link_iface.advance(link_port, local, link_safe, request, &wake);
   link_grant = (wake & RETRO_LINK_WAKE_DETACHED) ? RETRO_LINK_UNBOUNDED : grant;

   linkDrainIncoming();
}

/* One CPU cycle, and the ticks it covers. */
static void linkStep(void)
{
   unsigned cycles = (unsigned)(vmu->cpu->getCurrentFrequency() / FPS);

   if(cycles == 0)
      cycles = 1;

   linkApplyDue();
   vmu->runCycle();

   link_acc  += LINK_SPAN;
   link_tick += link_acc / cycles;
   link_acc  %= cycles;

   linkPumpOutgoing();
}

/* One retro_run on the link: exactly LINK_SPAN ticks, from the last frame
   edge. The CPU never runs past a grant except to finish the cycle it is in,
   which then counts as stopped at the grant and carries over, and the frame
   end is published only once a grant has reached it. */
static void linkRunFrame(void)
{
   uint64_t frame_end = link_edge + LINK_SPAN;
   unsigned peers     = 0;
   bool     cabled;

   /* The frame-start advance, asking for nothing. */
   link_grant = RETRO_LINK_UNBOUNDED;
   linkAdvance(link_edge, link_edge);

   /* Membership changes only at a frame edge, so this is where it is read. */
   cabled = link_iface.peers(link_port, &peers) >= 0 && peers >= 2;
   vmu->serial->setCabled(cabled);

   /* Connector pin 6, which is how software notices a peer is there at all,
      and what it checks before going near the serial port. */
   vmu->linkConnectorBits = cabled ? 0x08 : 0;

   /* The last cycle can carry the clock past the frame end while the grant
      is still short of it. The frame end is not published until a grant
      reaches it: a peer may yet send a byte stamped before it, and it has to
      land at its stamp, not at an edge this end published early. */
   while(link_tick < frame_end
         || (link_grant != RETRO_LINK_UNBOUNDED && link_grant < frame_end))
   {
      uint64_t bound;

      if(link_grant != RETRO_LINK_UNBOUNDED && link_tick < link_grant)
         bound = link_grant;
      else
      {
         uint64_t local = link_tick;
         uint64_t step;

         if(link_grant != RETRO_LINK_UNBOUNDED && local > link_grant)
            local = link_grant;
         if(local < link_pos)
            local = link_pos;

         step = local + LINK_HORIZON;
         if(link_safe < step)
            link_safe = step;
         if(step > frame_end)
            step = frame_end;

         linkAdvance(local, step);
         bound = link_grant == RETRO_LINK_UNBOUNDED ? frame_end : link_grant;
      }

      if(bound > frame_end)
         bound = frame_end;

      while(link_tick < bound)
         linkStep();
   }

   /* The frame-end publish: local and request both the frame-end tick. */
   linkAdvance(frame_end, frame_end);
   link_edge = frame_end;
}

/* The link's half of a save state, after the machine's: a fixed size, so that
   retro_serialize_size does not change, little-endian whatever the host. */
#define LINK_STATE_MAGIC   0x4b4e4c56u /* "VLNK" */
#define LINK_STATE_VERSION 1u
#define LINK_STATE_SIZE    (4 + 4 + 8 * 5 + 4 + 4 + LINK_PENDING_MAX * 10)

static byte *linkPut(byte *p, uint64_t v, unsigned bytes)
{
   unsigned i;
   for(i = 0; i < bytes; i++)
      *p++ = (byte)(v >> (8 * i));
   return p;
}

static const byte *linkGet(const byte *p, uint64_t *v, unsigned bytes)
{
   unsigned i;
   *v = 0;
   for(i = 0; i < bytes; i++)
      *v |= (uint64_t)*p++ << (8 * i);
   return p;
}

static void linkSave(byte *p)
{
   unsigned i;

   memset(p, 0, LINK_STATE_SIZE);
   p = linkPut(p, LINK_STATE_MAGIC, 4);
   p = linkPut(p, LINK_STATE_VERSION, 4);
   p = linkPut(p, link_tick, 8);
   p = linkPut(p, link_safe, 8);
   p = linkPut(p, link_edge, 8);
   p = linkPut(p, link_pos, 8);
   p = linkPut(p, link_grant, 8);
   p = linkPut(p, link_acc, 4);
   p = linkPut(p, link_pending_count, 4);
   for(i = 0; i < link_pending_count; i++)
   {
      p = linkPut(p, link_pending_q[i].tick, 8);
      p = linkPut(p, link_pending_q[i].iface, 1);
      p = linkPut(p, link_pending_q[i].value, 1);
   }
}

static bool linkLoad(const byte *p)
{
   uint64_t magic, version, acc, count, v;
   unsigned i;

   p = linkGet(p, &magic, 4);
   p = linkGet(p, &version, 4);
   if(magic != LINK_STATE_MAGIC || version != LINK_STATE_VERSION)
      return false;

   p = linkGet(p, &link_tick, 8);
   p = linkGet(p, &link_safe, 8);
   p = linkGet(p, &link_edge, 8);
   p = linkGet(p, &link_pos, 8);
   p = linkGet(p, &link_grant, 8);
   p = linkGet(p, &acc, 4);
   p = linkGet(p, &count, 4);
   if(count > LINK_PENDING_MAX)
      count = 0;
   link_acc           = (uint32_t)acc;
   link_pending_count = (unsigned)count;
   for(i = 0; i < link_pending_count; i++)
   {
      p = linkGet(p, &link_pending_q[i].tick, 8);
      p = linkGet(p, &v, 1);
      link_pending_q[i].iface = (byte)v;
      p = linkGet(p, &v, 1);
      link_pending_q[i].value = (byte)v;
   }
   return true;
}

RETRO_API void retro_set_environment(retro_environment_t env)
{
   struct retro_vfs_interface_info vfs_iface_info;

   environment_cb = env;

   env(RETRO_ENVIRONMENT_SET_VARIABLES, options);

   {
      struct retro_log_callback log;
      log.log = NULL;
      if (env(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &log) && log.log)
         log_cb = log.log;
      else
         log_cb = fallback_log;
   }

   /* Take the frontend's VFS when it offers one. Every file this core touches
      already goes through RFILE - the ROM in retro_load_game, the flash save
      file, VMU::loadBIOS - so this hand-off is all that is needed for paths
      stdio cannot open on its own. Android's SAF hands out content:// URIs,
      and this core is need_fullpath, so it opens those paths itself. */
   vfs_iface_info.required_interface_version = 1;
   vfs_iface_info.iface                      = NULL;
   if (env(RETRO_ENVIRONMENT_GET_VFS_INTERFACE, &vfs_iface_info))
      filestream_vfs_init(&vfs_iface_info);
}

RETRO_API void retro_set_video_refresh(retro_video_refresh_t vr)
{
	video_cb = vr;
}

RETRO_API void retro_set_audio_sample(retro_audio_sample_t sample)
{
	audio_cb = sample;
}

RETRO_API void retro_set_audio_sample_batch(retro_audio_sample_batch_t batch)
{
	audio_batch_cb = batch;
}

RETRO_API void retro_set_input_poll(retro_input_poll_t ipoll)
{
	input_poll_cb = ipoll;
}

RETRO_API void retro_set_input_state(retro_input_state_t istate)
{
	input_state_cb = istate;
}

RETRO_API void retro_init(void)
{
	/* rtime_localtime, which VMU::setDate uses, needs this. */
	rtime_init();

	frameBuffer = (uint16_t*)calloc(SCREEN_WIDTH*SCREEN_HEIGHT_ICONS,
	                                sizeof(uint16_t));
	vmu         = new VMU(frameBuffer);
}

RETRO_API void retro_deinit(void)
{
	delete vmu;
	if(frameBuffer)
      free(frameBuffer);
	if(romData)
      free(romData);
   frameBuffer = NULL;
   romData     = NULL;

   rtime_deinit();
}

RETRO_API unsigned retro_api_version(void)
{
	return RETRO_API_VERSION;
}

RETRO_API void retro_get_system_info(struct retro_system_info *info)
{
	info->library_name     = "VeMUlator";
	info->library_version  = "0.1";
	info->valid_extensions = "vms|bin|dci";
	info->need_fullpath    = true;
	info->block_extract    = false;
}

RETRO_API void retro_get_system_av_info(struct retro_system_av_info *info)
{
	readIconOption();

	info->geometry.base_width   = SCREEN_WIDTH;
	info->geometry.base_height  = screenHeight();
	info->geometry.max_width    = SCREEN_WIDTH;
	info->geometry.max_height   = SCREEN_HEIGHT_ICONS;
	info->geometry.aspect_ratio = 0;
	
	info->timing.fps            = FPS;
	info->timing.sample_rate    = SAMPLE_RATE;
}

RETRO_API void retro_set_controller_port_device(
      unsigned port, unsigned device)
{
	
}
 
void processInput()
{
   byte P3_reg, P3_int;
   int pressFlag = 0;

   input_poll_cb();

   if(!vmu->cpu->P3_taken)
      return;	//Don't accept new input until previous is processed

   P3_reg = vmu->ram->readByte_RAW(P3);
   P3_int = vmu->ram->readByte_RAW(P3INT);
   P3_reg = ~P3_reg;	//Active low

   //Up
   if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_UP))
   {
      P3_reg |= 1;
      pressFlag++;
   }
   else P3_reg &= 0xFE;

   //Down
   if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_DOWN))
   {
      P3_reg |= 2;
      pressFlag++;
   }
   else P3_reg &= 0xFD;

   //Left
   if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_LEFT))
   {
      P3_reg |= 4;
      pressFlag++;
   }
   else P3_reg &= 0xFB;

   //Right
   if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_RIGHT))
   {
      P3_reg |= 8;
      pressFlag++;
   }
   else P3_reg &= 0xF7;

   //A
   if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_A))
   {
      P3_reg |= 16;
      pressFlag++;
   }
   else P3_reg &= 0xEF;

   //B
   if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_B))
   {
      P3_reg |= 32;
      pressFlag++;
   }
   else P3_reg &= 0xDF;

   /* MODE and SLEEP are only meaningful to the BIOS; without one the HLE
      boot hangs on them, so they stay dead in that case. */
   if(vmu->hasBIOS())
   {
      //Mode
      if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_START))
      {
         P3_reg |= 64;
         pressFlag++;
      }
      else P3_reg &= 0xBF;

      //Sleep
      if(input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_SELECT))
      {
         P3_reg |= 128;
         pressFlag++;
      }
      else P3_reg &= 0x7F;
   }

   P3_reg = ~P3_reg;

   vmu->ram->writeByte_RAW(P3, P3_reg);

   if(pressFlag)
   {
      vmu->ram->writeByte_RAW(P3INT, P3_int | 2);
      vmu->intHandler->setP3();
      vmu->cpu->P3_taken = false;
   }

}

RETRO_API void retro_reset(void)
{
	vmu->reset();

	/* reset() throws away ROM and flash alike, so put both back. */
	if(biosPath[0])
		vmu->loadBIOS(biosPath);

	if(romData)
		vmu->flash->loadROM(romData, romSize, romType, romPath, flashWrite);

	vmu->startCPU();
}

RETRO_API void retro_run(void)
{
   unsigned i;
   unsigned int cyclesPassed;
	processInput();
	
	//Cycles passed since last screen refresh
	cyclesPassed = vmu->cpu->getCurrentFrequency() / FPS;
	
#ifdef VMU_LINK_SELFTEST
	/* Compiled out of every normal build. Stands in for guest code that drives
	   the serial port, so the link transport can be exercised end to end
	   without a mini-game that does it. */
	{
		static unsigned selftestFrame;

		/* CTRL has to be seen going 0 -> 1 by a cycle-sampling model, so the
		   clear and the set are put in different frames. Guest code gets this
		   for free: instructions take cycles. */
		switch(++selftestFrame % 40)
		{
			case 0:   /* clock a byte out */
				vmu->ram->writeByte_RAW(P1DDR, 0x05);
				vmu->ram->writeByte_RAW(P1FCR, 0x05);
				vmu->ram->writeByte_RAW(SBR,   0xF0);
				vmu->ram->writeByte_RAW(SBUF0, (byte)(selftestFrame / 40));
				vmu->ram->writeByte_RAW(SCON0, 0x08);
				break;
			case 10:  /* back to idle */
				vmu->ram->writeByte_RAW(SCON0, 0x00);
				break;
			case 20:  /* listen for one */
				vmu->ram->writeByte_RAW(P1DDR, 0x00);
				vmu->ram->writeByte_RAW(SCON0, 0x08);
				break;
			case 35:
				vmu->ram->writeByte_RAW(SCON0, 0x00);
				break;
		}
	}
#endif

	if(link_port)
		linkRunFrame();
	else
		for(i = 0; i < cyclesPassed; i++)
			vmu->runCycle();

	//Video
	vmu->video->drawFrame(frameBuffer);
	if(iconRow)
		vmu->video->drawIcons(frameBuffer);
	/* The LCD being off puts the icons out with the picture. */
	if(iconLeds)
		for(i = 0; i < ICON_COUNT; i++)
			setLed(i, (vmu->ram->readByte_RAW(MCR) & 8) && vmu->video->iconLit(i));
	if(vmu->ram->readByte_RAW(MCR) & 8)
      video_cb(frameBuffer, SCREEN_WIDTH, screenHeight(), SCREEN_WIDTH * 2);
	
	//Audio
	vmu->audio->generateSignal(audio_batch_cb);
}

/* Save states. The flash is most of the size -- it is 128KB of the machine and
   a game writes to it -- so a state is a little over that. It is a fixed size
   for a given build, which is what the frontend asks for once and then keeps
   handing back. */
RETRO_API size_t retro_serialize_size(void)
{
   if(!vmu)
      return 0;

   return vmu->serializeSize() + LINK_STATE_SIZE;
}

RETRO_API bool retro_serialize(void *data, size_t size)
{
   size_t machine;

   if(!vmu || !data)
      return false;

   machine = vmu->serializeSize();
   if(size < machine + LINK_STATE_SIZE || !vmu->saveState(data, machine))
      return false;

   linkSave((byte *)data + machine);
   return true;
}

RETRO_API bool retro_unserialize(const void *data, size_t size)
{
   size_t machine;

   if(!vmu || !data)
      return false;

   machine = vmu->serializeSize();
   if(!vmu->loadState(data, size))
      return false;

   /* A state from before the link was saved has none: the link carries on
      from where it stands. */
   if(size >= machine + LINK_STATE_SIZE)
      linkLoad((const byte *)data + machine);
   return true;
}

RETRO_API void retro_cheat_reset(void) { }

RETRO_API void retro_cheat_set(unsigned index, bool enabled, const char *code)
{
}

RETRO_API bool retro_load_game(const struct retro_game_info *game)
{
   size_t i;
   //Set environment variables
   enum retro_pixel_format format = RETRO_PIXEL_FORMAT_RGB565;
   environment_cb(RETRO_ENVIRONMENT_SET_PIXEL_FORMAT, &format);

   //Opening file
   RFILE *rom = rfopen(game->path, "rb");
   if(!rom)
      return false;
   rfseek(rom, 0, SEEK_END);
   romSize = rftell(rom);
   rfseek(rom, 0 , SEEK_SET);

   romData = (byte *)malloc(romSize);
   for(i = 0; i < romSize; i++)
      romData[i] = rfgetc(rom);

   rfclose(rom);

   //Check extension
   char *path = (char *)malloc(strlen(game->path) + 1);
   strcpy(path, game->path);
   // Last dot: directory names may contain dots too.
   char *ext = strrchr(path, '.');
   if(!ext)
   {
      free(path);
      return false;
   }

   //Check needed variables
   struct retro_variable var = {0};
   var.key = "enable_flash_write";
   environment_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var);

   //Loading ROM
   romType    = 0;
   flashWrite = false;
   if(!strcmp(ext, ".bin") || !strcmp(ext, ".BIN"))
   {
      //Check if user wants core to be able to write to flash
      flashWrite = (var.value && !strcmp(var.value, "enabled"));
   }
   else if(!strcmp(ext, ".vms") || !strcmp(ext, ".VMS")) romType = 1;
   else if(!strcmp(ext, ".dci") || !strcmp(ext, ".DCI")) romType = 2;

   strncpy(romPath, game->path, sizeof(romPath) - 1);
   romPath[sizeof(romPath) - 1] = 0;

   vmu->flash->loadROM(romData, romSize, romType, romPath, flashWrite);

   free(path);

   //Loading BIOS from the system directory, if the user provided one
   loadBIOS();

   //Joining the link bus, if the frontend hosts one
   linkAttach();

   /* "fixed" powers on at the same moment on every machine, which is what a
      netplay session needs: two peers seeding from their own wall clocks
      differ from the first frame. */
   var.key   = "clock";
   var.value = NULL;
   vmu->fixedClock = environment_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var)
         && var.value && !strcmp(var.value, "fixed");

   //Initializing system
   vmu->startCPU();

   return true;
}

RETRO_API bool retro_load_game_special(unsigned game_type, const struct retro_game_info *info, size_t num_info)
{
	return false;
}

RETRO_API void retro_unload_game(void)
{
	unsigned i;

	linkDetach();

	/* Leave nothing lit, and report every LED afresh for the next game. */
	if(iconLeds)
		for(i = 0; i < ICON_COUNT; i++)
			setLed(i, 0);
	for(i = 0; i < ICON_COUNT; i++)
		ledState[i] = -1;
	iconLeds = false;

	vmu->reset();
}

RETRO_API unsigned retro_get_region(void) { return RETRO_REGION_NTSC; }
/* The whole 128KB of flash is the save. A VMU has no separate save area: the
   mini-games live in the same flash the saves do, and a game writes its state
   back into its own file through the BIOS firmware call. Handing the frontend
   the flash rather than a private buffer also means the .srm is a VMU image,
   usable as a .bin. */
RETRO_API void *retro_get_memory_data(unsigned id)
{
   if(id != RETRO_MEMORY_SAVE_RAM || !vmu)
      return NULL;

   return vmu->flash->getDataPointer();
}

RETRO_API size_t retro_get_memory_size(unsigned id)
{
   if(id != RETRO_MEMORY_SAVE_RAM || !vmu)
      return 0;

   return VE_VMS_FLASH::DATA_SIZE;
}
