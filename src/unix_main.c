/* umac SDL2 main application
 *
 * Opens an SDL2 window, allocates RAM/loads and patches ROM, routes
 * mouse/keyboard updates to umac, and blits framebuffer to the
 * display.
 *
 * Copyright 2024 Matt Evans
 * Copyright 2026 Leap
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation files
 * (the "Software"), to deal in the Software without restriction,
 * including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software,
 * and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
 * BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
 * ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <getopt.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <errno.h>
#include <math.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#if ENABLE_AUDIO
#include <stdatomic.h>
#endif
#include "SDL.h"

#include "rom.h"
#include "umac.h"
#include "machw.h"
#include "disc.h"
#include "scsi.h"
#include "scc.h"
#include "serial.h"

#include "keymap_sdl.h"

#define UMAC_MEMSIZE_MAX 4096

static void     print_help(char *n)
{
        printf("Syntax: %s <options>\n"
               "\t-r, --rom <rom path>\t\tDefault 'rom.bin'\n"
               "\t-W, --dumprom <rom dump path>\tDump ROM after patching\n"
               "\t-d, --floppy <disk path>\tFloppy image (repeatable)\n"
               "\t-H, --scsi <disk path>\t\tSCSI disk image (repeatable, IDs from 0)\n"
               "\t-C, --cdrom <iso path>\t\tSCSI CD-ROM image (repeatable, IDs from 0)\n"
               "\t-R, --readonly\t\t\tMake the disks read-only\n"
               "\t-i, --trace\t\t\tDisassembled instruction trace\n"
               "\t-m, --mem <size>\t\tRAM size, maximum %d KB (default %d KB)\n"
               "\t-s, --screen <width>x<height>\tScreen size (default %dx%d)\n"
               "\t-S, --scale <scale>\t\tDisplay scale (default 1x)\n"
               "\t-M, --mouse <absolute|relative>\tMouse positioning mode\n"
               "\t-T, --speed <Nx|max>\t\tEmulation speed (default 1x)\n"
               "\t-A, --serial-a <mode>\t\tSCC A (modem): none|stdio|pty|tcp:<port>|unix:<path>\n"
               "\t-B, --serial-b <mode>\t\tSCC B (printer): none|stdio|pty|tcp:<port>|unix:<path>\n", n,
               UMAC_MEMSIZE_MAX, UMAC_MEMSIZE,
               DISP_WIDTH, DISP_HEIGHT);
}

static int      parse_ram_size(const char *arg, int *ram_kb)
{
        char *end;
        long v = strtol(arg, &end, 10);

        if (end == arg || v <= 0)
                return -1;

        if (*end == 'm' || *end == 'M') {
                v *= 1024;
                end++;
        } else if (*end == 'k' || *end == 'K') {
                end++;
        }
        if (*end == 'b' || *end == 'B')
                end++;

        if (*end || v > UMAC_MEMSIZE_MAX)
                return -1;

        *ram_kb = v;
        return 0;
}

static int      parse_screen_size(const char *arg, int *width, int *height)
{
        char sep, extra;
        int n = sscanf(arg, "%d%c%d%c", width, &sep, height, &extra);

        if (n != 3 || (sep != 'x' && sep != 'X' && sep != ','))
                return -1;

        if (*width <= 0 || *height <= 0)
                return -1;

        return 0;
}

static int      parse_screen_scale(const char *arg, double *scale)
{
        char *end;
        double v = strtod(arg, &end);

        if (end == arg)
                return -1;

        if (*end == 'x')
                end++;

        if (*end)
                return -1;

        *scale = v;
        return 0;
}

static int      parse_mouse_mode(const char *arg, int *absmouse)
{
        if (!strcasecmp(arg, "abs") || !strcasecmp(arg, "absolute")) {
                *absmouse = 1;
                return 0;
        }
        if (!strcasecmp(arg, "rel") || !strcasecmp(arg, "relative")) {
                *absmouse = 0;
                return 0;
        }
        return -1;
}

static uint64_t now_ns(void)
{
        struct timespec ts;

        clock_gettime(CLOCK_MONOTONIC, &ts);
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

/* Parse "max", "1x", "2.5x", or a bare number into a multiplier.
 * Returns 0 for max/uncapped. */
static int parse_speed(const char *arg, double *mult)
{
        char *end;
        double v;

        if (!arg || !*arg)
                return -1;
        if (!strcasecmp(arg, "max")) {
                *mult = 0.0;
                return 0;
        }

        v = strtod(arg, &end);
        if (end == arg)
                return -1;
        if (*end == 'x' || *end == 'X')
                end++;
        if (*end)
                return -1;
        if (!isfinite(v) || v < 0.0)
                return -1;

        *mult = v;
        return 0;
}

static const struct option long_options[] = {
        { "rom",      required_argument, NULL, 'r' },
        { "floppy",   required_argument, NULL, 'd' },
        { "scsi",     required_argument, NULL, 'H' },
        { "cdrom",    required_argument, NULL, 'C' },
        { "dumprom",  required_argument, NULL, 'W' },
        { "readonly", no_argument,       NULL, 'R' },
        { "trace",    no_argument,       NULL, 'i' },
        { "help",     no_argument,       NULL, 'h' },
        { "mem",      required_argument, NULL, 'm' },
        { "screen",   required_argument, NULL, 's' },
        { "scale",    required_argument, NULL, 'S' },
        { "mouse",    required_argument, NULL, 'M' },
        { "speed",    required_argument, NULL, 'T' },
        { "serial-a", required_argument, NULL, 'A' },
        { "serial-b", required_argument, NULL, 'B' },
        { NULL,       0,                 NULL, 0 }
};

static double   disp_scale = 1.0;
static uint32_t *framebuffer;

/* Blit a 1bpp FB to a 32BPP RGBA output.  SDL2 doesn't appear to support
 * bitmap/1bpp textures, so expand.
 */
static void     copy_fb(uint32_t *fb_out, uint8_t *fb_in, int width, int height)
{
        // Output L-R, big-endian shorts, with bits in MSB-LSB order:
        for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x += 16) {
                        uint8_t plo = fb_in[x/8 + (y * width/8) + 0];
                        uint8_t phi = fb_in[x/8 + (y * width/8) + 1];
                        for (int i = 0; i < 8; i++) {
                                *fb_out++ = (plo & (0x80 >> i)) ? 0 : 0xffffffff;
                        }
                        for (int i = 0; i < 8; i++) {
                                *fb_out++ = (phi & (0x80 >> i)) ? 0 : 0xffffffff;
                        }
                }
        }
}

#if ENABLE_AUDIO
// audio_callback is called from a thread, so pending_v_retrace can't be a regular variable
atomic_int pending_v_retrace;
static int volscale;
uint8_t *audio_base;

int16_t audio[370];

void umac_audio_cfg(int umac_volume, int umac_sndres) {
        volscale = umac_sndres ? 0 : 65536 * umac_volume / 7;
}

void umac_audio_trap() {
    int32_t  offset = 128;
    uint16_t *audiodata = (uint16_t*)audio_base;
    int scale = volscale;
    if (!scale) {
        memset(audio, 0, sizeof(audio));
        return;
    }
    int16_t *stream = audio;
    for(int i=0; i<370; i++) {
        int32_t a = (*audiodata++ & 0xff) - offset;
        a = (a * scale) >> 8;
        *stream++ = a;
    }
}

static void audio_callback(void *userdata, Uint8 *stream_in, int len_bytes) {
        (void) userdata;
        assert(len_bytes == sizeof(audio));
        atomic_store(&pending_v_retrace, 1);
        memcpy(stream_in, audio, sizeof(audio));
}
#endif

/**********************************************************************/

/* The emulator core expects to be given ROM and RAM pointers,
 * with ROM already pre-patched.  So, load the file & use the
 * helper to patch it, then pass it in.
 *
 * In an embedded scenario the ROM is probably const and in flash,
 * and so ought to be pre-patched.
 */
int     main(int argc, char *argv[])
{
        void *ram_base;
        void *rom_base;
        void *disc_base;
        char *rom_filename = "rom.bin";
        char *rom_dump_filename = NULL;
        char *ram_filename = "ram.bin";
        char *disc_filenames[DISC_NUM_DRIVES] = {0};
        char *scsi_filenames[SCSI_NUM_IDS] = {0};
        int scsi_is_cd[SCSI_NUM_IDS] = {0};
        int num_discs = 0;
        int num_scsi = 0;
        char *serial_a = NULL;
        char *serial_b = NULL;
        int ofd;
        int ch;
        int long_index = 0;
        int opt_disassemble = 0;
        int opt_readonly = 0;
        int opt_absmouse = 1;
        double opt_speed = 1.0;
        int disp_width = DISP_WIDTH;
        int disp_height = DISP_HEIGHT;
        int ram_size_kb = UMAC_MEMSIZE;
        unsigned int ram_size;

        ////////////////////////////////////////////////////////////////////////
        // Args

        while ((ch = getopt_long(argc, argv, "r:d:H:C:W:ihRm:s:S:M:T:A:B:",
                                 long_options, &long_index)) != -1) {
                switch (ch) {
                case 'r':
                        rom_filename = strdup(optarg);
                        break;

                case 'i':
                        opt_disassemble = 1;
                        break;

                case 'd':
                        if (num_discs >= DISC_NUM_DRIVES) {
                                fprintf(stderr, "Too many floppy images "
                                        "(maximum %d)\n", DISC_NUM_DRIVES);
                                return 1;
                        }
                        disc_filenames[num_discs++] = strdup(optarg);
                        break;

                case 'H':
                        if (num_scsi >= SCSI_NUM_IDS - 1) {
                                fprintf(stderr, "Too many SCSI images "
                                        "(maximum %d)\n", SCSI_NUM_IDS - 1);
                                return 1;
                        }
                        scsi_filenames[num_scsi] = strdup(optarg);
                        {
                                const char *dot = strrchr(optarg, '.');

                                if (dot && (!strcasecmp(dot, ".iso") ||
                                            !strcasecmp(dot, ".cdr")))
                                        scsi_is_cd[num_scsi] = 1;
                        }
                        num_scsi++;
                        break;

                case 'C':
                        if (num_scsi >= SCSI_NUM_IDS - 1) {
                                fprintf(stderr, "Too many SCSI images "
                                        "(maximum %d)\n", SCSI_NUM_IDS - 1);
                                return 1;
                        }
                        scsi_filenames[num_scsi] = strdup(optarg);
                        scsi_is_cd[num_scsi] = 1;
                        num_scsi++;
                        break;

                case 'R':
                        opt_readonly = 1;
                        break;

                case 'W':
                        rom_dump_filename = strdup(optarg);
                        break;

                case 'm':
                        if (parse_ram_size(optarg, &ram_size_kb)) {
                                fprintf(stderr, "Invalid RAM size '%s'\n",
                                        optarg);
                                return 1;
                        }
                        break;

                case 's':
                        if (parse_screen_size(optarg, &disp_width, &disp_height)) {
                                fprintf(stderr, "Invalid screen size '%s' "
                                        "(expected <width>x<height>)\n", optarg);
                                return 1;
                        }
                        break;

                case 'S':
                        if (parse_screen_scale(optarg, &disp_scale)) {
                                fprintf(stderr, "Invalid screen scale '%s'\n",
                                        optarg);
                                return 1;
                        }
                        break;

                case 'M':
                        if (parse_mouse_mode(optarg, &opt_absmouse)) {
                                fprintf(stderr, "Invalid mouse mode '%s' "
                                        "(expected 'absolute' or 'relative')\n",
                                        optarg);
                                return 1;
                        }
                        break;

                case 'T':
                        if (parse_speed(optarg, &opt_speed)) {
                                fprintf(stderr, "Invalid speed '%s' "
                                        "(expected Nx or max)\n", optarg);
                                return 1;
                        }
                        break;

                case 'A':
                        serial_a = strdup(optarg);
                        break;

                case 'B':
                        serial_b = strdup(optarg);
                        break;

                case 'h':
                default:
                        print_help(argv[0]);
                        return 1;
                }
        }

        if (serial_a && serial_b &&
            !strcmp(serial_a, "stdio") && !strcmp(serial_b, "stdio")) {
                fprintf(stderr, "Only one serial channel may use stdio\n");
                return 1;
        }
        if ((serial_a && !strcmp(serial_a, "stdio")) ||
            (serial_b && !strcmp(serial_b, "stdio"))) {
                if (serial_stdio_prepare() < 0) {
                        fprintf(stderr, "Failed to prepare stdio serial mode\n");
                        return 1;
                }
        }

        ram_size = ram_size_kb * 1024;
        if ((long)disp_width * disp_height / 8 + 0x380 > (long)ram_size) {
                fprintf(stderr, "Screen %dx%d does not fit in %d KB of RAM\n",
                        disp_width, disp_height, ram_size_kb);
                return 1;
        }

        umac_configure(ram_size, disp_width, disp_height);
        framebuffer = malloc((size_t)disp_width * disp_height *
                             sizeof(*framebuffer));
        if (!framebuffer) {
                perror("framebuffer");
                return 1;
        }
        printf("Configuration: %d KB RAM, %dx%dx1 screen, speed ",
               ram_size_kb, disp_width, disp_height);
        if (opt_speed > 0.0)
                printf("%gx\n", opt_speed);
        else
                printf("max\n");

        ////////////////////////////////////////////////////////////////////////
        // Load memories/discs

        printf("Opening ROM '%s'\n", rom_filename);
        ofd = open(rom_filename, O_RDONLY);
        if (ofd < 0) {
                perror("ROM");
                return 1;
        }

        struct stat sb;
        fstat(ofd, &sb);
        off_t _rom_size = sb.st_size;
        rom_base = mmap(0, _rom_size, PROT_READ | PROT_WRITE, MAP_PRIVATE, ofd, 0);
        if (rom_base == MAP_FAILED) {
                printf("Can't mmap ROM!\n");
                return 1;
        }
        if (rom_patch(rom_base, disp_width, disp_height, ram_size)) {
                printf("Failed to patch ROM\n");
                return 1;
        }
        if (rom_dump_filename) {
                int rfd = open(rom_dump_filename, O_CREAT | O_TRUNC | O_RDWR, 0655);
                if (rfd < 0) {
                        perror("ROM dump");
                        return 1;
                }
                ssize_t written = write(rfd, rom_base, _rom_size);
                if (written < 0) {
                        perror("ROM dump write");
                        return 1;
                }
                if (written < _rom_size) {
                        printf("*** WARNING: Short write to %s!\n",
                               rom_dump_filename);
                } else {
                        printf("Dumped ROM to %s\n", rom_dump_filename);
                }
                close(rfd);
        }

        /* Set up RAM, shared file map: */
        ofd = open(ram_filename, O_CREAT | O_TRUNC | O_RDWR, 0644);
        if (ofd < 0) {
                perror("RAM");
                return 1;
        }
        if (ftruncate(ofd, ram_size)) {
                perror("RAM ftruncate");
                return 1;
        }
        ram_base = mmap(0, ram_size, PROT_READ | PROT_WRITE, MAP_SHARED, ofd, 0);
        if (ram_base == MAP_FAILED) {
                perror("RAM mmap");
                return 1;
        }
        printf("RAM mapped at %p, size %u\n", (void *)ram_base, ram_size);

        disc_descr_t discs[DISC_NUM_DRIVES] = {0};
        disc_descr_t scsi_discs[SCSI_NUM_IDS] = {0};

        for (int i = 0; i < num_discs; i++) {
                printf("Opening floppy %d '%s'\n", i, disc_filenames[i]);
                ofd = open(disc_filenames[i],
                           opt_readonly ? O_RDONLY : O_RDWR);
                if (ofd < 0) {
                        perror("Floppy");
                        return 1;
                }

                fstat(ofd, &sb);
                size_t disc_size = sb.st_size;

                disc_base = mmap(0, disc_size, PROT_READ | PROT_WRITE,
                                 opt_readonly ? MAP_PRIVATE : MAP_SHARED,
                                 ofd, 0);
                if (disc_base == MAP_FAILED) {
                        printf("Can't mmap floppy!\n");
                        return 1;
                }
                printf("Floppy mapped at %p, size %ld\n",
                       (void *)disc_base, disc_size);

                discs[i].base = disc_base;
                discs[i].read_only = opt_readonly;
                discs[i].size = disc_size;
        }

        for (int i = 0; i < num_scsi; i++) {
                int readonly = opt_readonly || scsi_is_cd[i];

                printf("Opening SCSI %s %d '%s'\n",
                       scsi_is_cd[i] ? "CD-ROM" : "disk", i,
                       scsi_filenames[i]);
                ofd = open(scsi_filenames[i],
                           readonly ? O_RDONLY : O_RDWR);
                if (ofd < 0) {
                        perror("SCSI image");
                        return 1;
                }

                fstat(ofd, &sb);
                size_t disc_size = sb.st_size;

                disc_base = mmap(0, disc_size,
                                 readonly ? PROT_READ :
                                            (PROT_READ | PROT_WRITE),
                                 readonly ? MAP_PRIVATE : MAP_SHARED,
                                 ofd, 0);
                if (disc_base == MAP_FAILED) {
                        printf("Can't mmap SCSI image!\n");
                        return 1;
                }
                printf("SCSI %s mapped at %p, size %ld\n",
                       scsi_is_cd[i] ? "CD-ROM" : "disk",
                       (void *)disc_base, disc_size);

                scsi_discs[i].base = disc_base;
                scsi_discs[i].read_only = readonly;
                scsi_discs[i].size = disc_size;
        }

        ////////////////////////////////////////////////////////////////////////
        // SDL/UI init

        SDL_Renderer *renderer;
        SDL_Texture *texture;

        SDL_Init(SDL_INIT_VIDEO
#if ENABLE_AUDIO
                | SDL_INIT_AUDIO
#endif
);
        SDL_Window *window = SDL_CreateWindow("umac",
                                              SDL_WINDOWPOS_UNDEFINED,
                                              SDL_WINDOWPOS_UNDEFINED,
                                              (int)(disp_width * disp_scale),
                                              (int)(disp_height * disp_scale),
                                              0);
        if (!window) {
                perror("SDL window");
                return 1;
        }

        if (!opt_absmouse) {
            SDL_SetWindowGrab(window, SDL_TRUE);
            SDL_SetRelativeMouseMode(SDL_TRUE);
        } else {
            SDL_ShowCursor(SDL_DISABLE);
        }

        if (disp_scale - (int)disp_scale != 0) {
            SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "linear");
        } else {
            SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "nearest");
        }

        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
        if (!renderer) {
                perror("SDL renderer");
                return 1;
        }

        texture = SDL_CreateTexture(renderer,
                                    SDL_PIXELFORMAT_RGBA32,
                                    SDL_TEXTUREACCESS_STREAMING,
                                    disp_width,
                                    disp_height);
        if (!texture) {
                perror("SDL texture");
                return 1;
        }

#if ENABLE_AUDIO
        SDL_AudioSpec desired, obtained;

        audio_base = (uint8_t*)ram_base + umac_get_audio_offset();

        SDL_zero(desired);
        desired.freq = 22256; // wat
        desired.channels = 1;
        desired.samples = 370;
        desired.userdata = (uint8_t*)ram_base + umac_get_audio_offset();
        desired.callback = audio_callback;
        desired.format = AUDIO_S16;

        SDL_AudioDeviceID audio_device = SDL_OpenAudioDevice(NULL, 0, &desired, &obtained, 0);
        if (!audio_device) {
                char buf[500];
                SDL_GetErrorMsg(buf, sizeof(buf));
                printf("SDL audio_deviceSDL_GetError() -> %s\n", buf);
                return 1;
        }
#endif

        ////////////////////////////////////////////////////////////////////////
        // Emulator init

        umac_init(ram_base, rom_base, discs);
        for (int i = 0; i < num_scsi; i++) {
                int r = scsi_is_cd[i] ?
                        scsi_attach_cdrom(i, &scsi_discs[i]) :
                        scsi_attach(i, &scsi_discs[i]);
                if (r < 0) {
                        fprintf(stderr, "Failed to attach SCSI image %d\n", i);
                        return 1;
                }
        }
        umac_opt_disassemble(opt_disassemble);

        scc_set_tx_callback(serial_tx);
        if (serial_init(0, serial_a) < 0 ||
            serial_init(1, serial_b) < 0) {
                fprintf(stderr, "Failed to initialise serial bridge\n");
                serial_shutdown();
                return 1;
        }

#if ENABLE_AUDIO
        // Default state is paused, this unpauses it
        SDL_PauseAudioDevice(audio_device, 0);
#endif

        ////////////////////////////////////////////////////////////////////////
        // Main loop

        int done = 0;
        int mouse_button = 0;
#if !ENABLE_AUDIO
        uint64_t last_vsync = 0;
#endif
        uint64_t last_1hz = 0;
        uint64_t speed_start_ns = now_ns();
        uint64_t speed_start_cycles = umac_get_cycles();
        do {
                struct timeval tv_now;
                SDL_Event event;
                int mousex = 0;
                int mousey = 0;
                int send_mouse = 0;
                static int absmousex, absmousey;
                serial_poll();
                while (SDL_PollEvent(&event)) {
                        switch (event.type) {
                        case SDL_QUIT:
                                done = 1;
                                break;

                        case SDL_KEYDOWN:
                        case SDL_KEYUP: {
                                int c = SDLScan2MacKeyCode(event.key.keysym.scancode);
                                c = (c << 1) | 1;
                                printf("Key 0x%x -> 0x%x\n", event.key.keysym.scancode, c);
                                if (c != MKC_None)
                                        umac_kbd_event(c, (event.type == SDL_KEYDOWN));
                        } break;

                        case SDL_MOUSEMOTION:
                                send_mouse = 1;
                                absmousex = (int)(event.motion.x / disp_scale);
                                absmousey = (int)(event.motion.y / disp_scale);
                                mousex += event.motion.xrel;
                                mousey -= event.motion.yrel;
                                break;

                        case SDL_MOUSEBUTTONDOWN:
                                send_mouse = 1;
                                mouse_button = 1;
                                break;

                        case SDL_MOUSEBUTTONUP:
                                send_mouse = 1;
                                mouse_button = 0;
                                break;
                        }
                }

                if (send_mouse) {
                    if (opt_absmouse) {
                        umac_absmouse(absmousex, absmousey, mouse_button);
                    } else {
                        umac_mouse((int)(mousex / disp_scale),
                                   (int)(mousey / disp_scale), mouse_button);
                    }
                }

                done |= umac_loop();

                if (opt_speed > 0.0) {
                        uint64_t elapsed = now_ns() - speed_start_ns;
                        double target = (double)(umac_get_cycles() -
                                                 speed_start_cycles) *
                                        1000000000.0 /
                                        (CPU_HZ * opt_speed);

                        if (target > (double)elapsed) {
                                uint64_t need = (uint64_t)(target - elapsed);
                                struct timespec req;

                                req.tv_sec = need / 1000000000ULL;
                                req.tv_nsec = need % 1000000000ULL;
                                while (nanosleep(&req, &req) == -1 &&
                                       errno == EINTR)
                                        ;
                        }
                }

                gettimeofday(&tv_now, NULL);
                uint64_t now_usec = (tv_now.tv_sec * 1000000) + tv_now.tv_usec;

                /* Passage of time: */
#if ENABLE_AUDIO
                int do_v_retrace = atomic_exchange(&pending_v_retrace, 0);
#else
                int do_v_retrace = (now_usec - last_vsync) >= 16667;
#endif
                if (do_v_retrace) {
                        umac_vsync_event();

                        copy_fb(framebuffer, ram_get_base() + umac_get_fb_offset(),
                                disp_width, disp_height);

#if 0
        uint16_t *audioptr = (uint16_t*)((uint8_t*)ram_base + umac_get_audio_offset());
        for(int i=0; i<disp_height; i++) {
            int d = *audioptr++ & 0xff;
            for(int j=0; j<8; j++) {
                if (d & (1 << j)) {
                    uint32_t fbdata = framebuffer[j + i * disp_width];
                    fbdata = (fbdata & ~0xff) | ((d & (1 << j)) ? 0xff : 0);
                    framebuffer[j + i * disp_width] = fbdata;
                }
            }
        }
#endif
                        SDL_UpdateTexture(texture, NULL, framebuffer,
                                          disp_width * sizeof (Uint32));
                        /* Scales texture up to window size */
                        SDL_RenderCopy(renderer, texture, NULL, NULL);
                        SDL_RenderPresent(renderer);
                }
                if ((now_usec - last_1hz) >= 1000000) {
                        umac_1hz_event();
                        last_1hz = now_usec;
                }
        } while (!done);

        serial_shutdown();
        return 0;
}
