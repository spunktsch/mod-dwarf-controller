#include "mode_aidax.h"
#include "hardware.h"
#include "naveg.h"
#include "glcd.h"
#include "fonts.h"
#include "ledz.h"
#include "ui_comm.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef VERSION_HASH
#define VERSION_HASH "aidax"
#endif

/* LED indices from MOD Dwarf board mapping */
#define AX_LED_FOOT_B   0
#define AX_LED_FOOT_C   1
#define AX_LED_FOOT_A   2
#define AX_LED_KNOB_1   3
#define AX_LED_KNOB_2   4
#define AX_LED_KNOB_3   5
#define AX_LED_MOD      6

#define AX_PARAM_NONE   0xFFFFu

/* Parameter value formatting types */
typedef enum {
    AX_FMT_DB = 0,
    AX_FMT_PCT,
    AX_FMT_HZ,
    AX_FMT_MS,
    AX_FMT_Q,
    AX_FMT_BOOL,
    AX_FMT_ENUM,
    AX_FMT_LOCKED
} ax_fmt_t;

typedef struct {
    uint16_t param_id;
    const char *label;
    float value;
    float min_val;
    float max_val;
    float step;
    float def_val;
    ax_fmt_t fmt;
    ax_fmt_t base_fmt;
    bool bipolar;
    const char * const *enum_labels;
    uint8_t enum_count;
} ax_param_t;

static const char * const k_gate_pos[]   = { "PRE", "POST", "DUAL" };
static const char * const k_eq_pos[]     = { "POST", "PRE" };
static const char * const k_oversmp[]    = { "1X", "2X", "4X" };
static const char * const k_cab_irs[]    = { "V30-I5", "GB-57", "T75-R", "112-C" };
static const char * const k_dly_modes[]  = { "DIGI", "TAPE", "BBD", "PING", "DUAL" };
static const char * const k_rvb_modes[]  = { "ROOM", "HALL", "PLAT", "SPRG" };
static const char * const k_rvb_eras[]   = { "70S", "80S", "NOW" };

static const char * const k_block_short[AX_BLOCK_COUNT] = {
    "GT", "AMP", "EQ", "CAB", "DLY", "RVB"
};

static const char * const k_block_full[AX_BLOCK_COUNT] = {
    "GATE", "AMP", "EQ", "CAB", "DELAY", "REVERB"
};

/* Per-block RGB LED palette (1:1 synchronized with Companion Web UI signal chain):
 * GATE=YELLOW(Amber), AMP=GREEN(Acid-Lime), EQ=RED(Crimson),
 * CAB=WHITE(Silkscreen), DELAY=CYAN, REVERB=MAGENTA */
static const uint8_t k_block_led_color[AX_BLOCK_COUNT] = {
    YELLOW,  /* GATE   (#F5A623) */
    GREEN,   /* AMP    (#9EF902) */
    RED,     /* EQ     (#F04E4E) */
    WHITE,   /* CAB    (#E8DFC8) */
    CYAN,    /* DELAY  (#7CE8FF) */
    MAGENTA  /* REVERB (#C77DFF) */
};

static const uint8_t k_block_subpages[AX_BLOCK_COUNT] = {
    3, /* GATE */
    2, /* AMP */
    3, /* EQ */
    2, /* CAB */
    3, /* DELAY */
    3  /* REVERB */
};

/* 6 blocks x 3 subpages x 3 encoders */
static ax_param_t g_params[AX_BLOCK_COUNT][3][3];
static bool g_block_enabled[AX_BLOCK_COUNT];
static bool g_global_bypass;
static ax_block_t g_active_block;
static ax_block_t g_picker_cursor;
static uint8_t g_active_subpage;
static uint8_t g_rig_index;
static char g_rig_name[20];
static char g_model_name[8];
static const char * const k_live_model_enum[1] = { g_model_name };
static bool g_amp_pot3_input;
static ax_param_t g_amp_input_param;
static ax_param_t g_amp_output_param;
static bool g_block_picker_open;
static bool g_rig_nav_open;
static bool g_tuner_active;
static bool g_tuner_mute;
static int8_t g_tuner_cents;
static uint16_t g_tuner_ref_hz;
static char g_tuner_note[8];
static uint8_t g_meter_in_pct;
static uint8_t g_meter_out_pct;
static bool g_meter_clip;
static bool g_fine_mode[3];
static TickType_t g_last_enc_tick[3];
static int8_t g_last_enc_dir[3];
static bool g_foot_held[3];
static bool g_foot_chord_used;

static void ax_emit(const char *line)
{
    static char tx_buf[64];
    size_t len = strlen(line);
    if (len == 0 || len >= sizeof(tx_buf))
        return;
    memcpy(tx_buf, line, len + 1);
    /* Include trailing NUL byte so the host extracts complete \0-delimited frames */
    ui_comm_webgui_send(tx_buf, (uint16_t)(len + 1));
}

static void ax_emit_param(uint16_t param_id, float value)
{
    if (param_id == AX_PARAM_NONE)
        return;
    char buf[32];
    int scaled = (int)(value * 100.0f + (value >= 0.0f ? 0.5f : -0.5f));
    int whole = scaled / 100;
    int frac = scaled % 100;
    if (frac < 0) frac = -frac;
    if (scaled < 0 && whole == 0)
        snprintf(buf, sizeof(buf), "ax_p %u -0.%02d", (unsigned)param_id, frac);
    else
        snprintf(buf, sizeof(buf), "ax_p %u %d.%02d", (unsigned)param_id, whole, frac);
    ax_emit(buf);
}

static void ax_emit_bypass(uint8_t block_id, bool enabled)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "ax_b %u %u", (unsigned)block_id, enabled ? 1u : 0u);
    ax_emit(buf);
}

static void ax_emit_tuner(bool active, bool mute)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "ax_t %u %u", active ? 1u : 0u, mute ? 1u : 0u);
    ax_emit(buf);
}

static void ax_emit_rig_step(int8_t delta)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "ax_r %d", (int)delta);
    ax_emit(buf);
}

static void ax_emit_model_step(int8_t delta)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "ax_m %d", (int)delta);
    ax_emit(buf);
}

static void sync_amp_pot3_slot(void)
{
    g_params[AX_BLOCK_AMP][0][2] = g_amp_pot3_input ? g_amp_input_param : g_amp_output_param;
}

static void set_param(ax_block_t blk, uint8_t sub, uint8_t enc,
                      uint16_t param_id, const char *label,
                      float val, float mn, float mx, float step,
                      ax_fmt_t fmt, bool bipolar,
                      const char * const *enums, uint8_t enum_count)
{
    ax_param_t *p = &g_params[blk][sub][enc];
    p->param_id = param_id;
    p->label = label;
    p->value = val;
    p->min_val = mn;
    p->max_val = mx;
    p->step = step;
    p->def_val = val;
    p->fmt = fmt;
    p->base_fmt = fmt;
    p->bipolar = bipolar;
    p->enum_labels = enums;
    p->enum_count = enum_count;
}

static uint8_t text_width_px(const char *s, const uint8_t *font)
{
    uint8_t cw = 4;
    if (font == Terminal5x7)
        cw = 6;
    else if (font == Terminal7x8)
        cw = 8;
    else if (font == Terminal3x5 || font == NULL)
        cw = 4;
    return (uint8_t)(strlen(s) * cw);
}

static void draw_text_centered(glcd_t *disp, uint8_t box_x, uint8_t box_w, uint8_t y,
                               const char *text, const uint8_t *font, uint8_t color)
{
    uint8_t w = text_width_px(text, font);
    uint8_t x = box_x;
    if (w < box_w)
        x = (uint8_t)(box_x + (box_w - w) / 2);
    glcd_text(disp, x, y, text, font, color);
}

static void format_param_value(const ax_param_t *p, char *buf, size_t len)
{
    int iv;
    switch (p->fmt) {
        case AX_FMT_DB:
            iv = (int)(p->value * 10.0f + (p->value >= 0.0f ? 0.5f : -0.5f));
            if (iv >= 0)
                snprintf(buf, len, "+%d.%d", iv / 10, iv % 10);
            else
                snprintf(buf, len, "-%d.%d", (-iv) / 10, (-iv) % 10);
            break;
        case AX_FMT_PCT:
            if (p->max_val <= 1.05f)
                snprintf(buf, len, "%d%%", (int)(p->value * 100.0f + 0.5f));
            else
                snprintf(buf, len, "%d%%", (int)(p->value + 0.5f));
            break;
        case AX_FMT_HZ:
            iv = (int)(p->value + 0.5f);
            if (iv >= 1000)
                snprintf(buf, len, "%d.%dk", iv / 1000, (iv % 1000) / 100);
            else
                snprintf(buf, len, "%dHz", iv);
            break;
        case AX_FMT_MS:
            snprintf(buf, len, "%dms", (int)(p->value + 0.5f));
            break;
        case AX_FMT_Q:
            iv = (int)(p->value * 10.0f + 0.5f);
            snprintf(buf, len, "%d.%d", iv / 10, iv % 10);
            break;
        case AX_FMT_BOOL:
            snprintf(buf, len, "%s", (p->value >= 0.5f) ? "ON" : "OFF");
            break;
        case AX_FMT_ENUM:
            iv = (int)(p->value + 0.5f);
            if (p->enum_labels && iv >= 0 && iv < (int)p->enum_count)
                snprintf(buf, len, "%s", p->enum_labels[iv]);
            else
                snprintf(buf, len, "%d", iv);
            break;
        case AX_FMT_LOCKED:
        default:
            snprintf(buf, len, "---");
            break;
    }
}

void AX_init(void)
{
    memset(g_params, 0, sizeof(g_params));

    /* Default signal-chain states */
    g_block_enabled[AX_BLOCK_GATE]   = true;
    g_block_enabled[AX_BLOCK_AMP]    = true;
    g_block_enabled[AX_BLOCK_EQ]     = true;
    g_block_enabled[AX_BLOCK_CAB]    = true;
    g_block_enabled[AX_BLOCK_DELAY]  = false;
    g_block_enabled[AX_BLOCK_REVERB] = true;

    g_global_bypass     = false;
    g_active_block      = AX_BLOCK_AMP;
    g_picker_cursor     = AX_BLOCK_AMP;
    g_active_subpage    = 0;
    g_rig_index         = 1;
    strncpy(g_rig_name, "CALIFORNIA CLN", sizeof(g_rig_name) - 1);
    strncpy(g_model_name, "DFLT", sizeof(g_model_name) - 1);
    g_amp_pot3_input    = false;
    g_block_picker_open = false;
    g_rig_nav_open      = false;
    g_tuner_active      = false;
    g_tuner_mute        = true;
    g_tuner_cents       = 0;
    g_tuner_ref_hz      = 440;
    strncpy(g_tuner_note, "A2", sizeof(g_tuner_note) - 1);
    g_meter_in_pct      = 0;
    g_meter_out_pct     = 0;
    g_meter_clip        = false;
    memset(g_fine_mode, 0, sizeof(g_fine_mode));
    memset(g_last_enc_tick, 0, sizeof(g_last_enc_tick));
    memset(g_last_enc_dir, 0, sizeof(g_last_enc_dir));
    memset(g_foot_held, 0, sizeof(g_foot_held));
    g_foot_chord_used   = false;

    /* AMP block (Page 1: MODEL, PARAM1, OUT/IN toggle; Page 2: PARAM2, OVERSMP, BYPASS) */
    set_param(AX_BLOCK_AMP, 0, 0, AX_PARAM_NONE, "MODEL", 0.0f, 0.0f, 0.0f, 1.0f, AX_FMT_ENUM, false, k_live_model_enum, 1);
    set_param(AX_BLOCK_AMP, 0, 1, 18, "PARAM1", 0.62f,  0.0f,  1.0f, 0.02f, AX_FMT_PCT,  false, NULL, 0);
    g_params[AX_BLOCK_AMP][0][1].fmt = AX_FMT_LOCKED;

    /* Dual-function Pot 3 storage (Pot 3 Push toggles between OUT and IN) */
    set_param(AX_BLOCK_AMP, 0, 2, 1,  "IN>O",   0.0f, -12.0f, 12.0f, 0.5f, AX_FMT_DB, true, NULL, 0);
    g_amp_input_param = g_params[AX_BLOCK_AMP][0][2];
    set_param(AX_BLOCK_AMP, 0, 2, 15, "OUT>I",  0.0f, -15.0f, 15.0f, 0.5f, AX_FMT_DB, true, NULL, 0);
    g_amp_output_param = g_params[AX_BLOCK_AMP][0][2];
    sync_amp_pot3_slot();

    set_param(AX_BLOCK_AMP, 1, 0, 19, "PARAM2", 0.50f,  0.0f,  1.0f, 0.02f, AX_FMT_PCT,  false, NULL, 0);
    g_params[AX_BLOCK_AMP][1][0].fmt = AX_FMT_LOCKED;
    set_param(AX_BLOCK_AMP, 1, 1, 76, "OVERSM", 0.0f,   0.0f,  2.0f, 1.0f,  AX_FMT_ENUM, false, k_oversmp, 3);
    set_param(AX_BLOCK_AMP, 1, 2, 2,  "BYPASS", 0.0f,   0.0f,  1.0f, 1.0f,  AX_FMT_BOOL, false, NULL, 0);

    /* GATE block (24..=34) */
    set_param(AX_BLOCK_GATE, 0, 0, 25, "THRESH",-48.0f,-90.0f,  0.0f, 1.0f, AX_FMT_DB,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 0, 1, 30, "RANGE", -60.0f,-90.0f,  0.0f, 2.0f, AX_FMT_DB,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 0, 2, 32, "POS",     0.0f,  0.0f,  2.0f, 1.0f, AX_FMT_ENUM, false, k_gate_pos, 3);

    set_param(AX_BLOCK_GATE, 1, 0, 27, "ATTACK",  2.0f,  0.1f, 50.0f, 1.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 1, 1, 28, "HOLD",   25.0f,  0.0f,200.0f, 5.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 1, 2, 29, "RELEAS", 80.0f, 10.0f,500.0f,10.0f, AX_FMT_MS,   false, NULL, 0);

    set_param(AX_BLOCK_GATE, 2, 0, 26, "HYST",    4.0f,  0.0f, 12.0f, 0.5f, AX_FMT_DB,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 2, 1, 34, "LOOKAH",  1.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);
    set_param(AX_BLOCK_GATE, 2, 2, 24, "BYPASS",  0.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);

    /* EQ block (3 subpages: Tone Stack + Power/Pos + Fine-Tune Freqs) */
    set_param(AX_BLOCK_EQ, 0, 0, 5,  "BASS",    1.5f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_EQ, 0, 1, 7,  "MID",    -0.5f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_EQ, 0, 2, 11, "TREBLE",  2.0f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);

    set_param(AX_BLOCK_EQ, 1, 0, 13, "DEPTH",   0.5f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_EQ, 1, 1, 14, "PRES",    1.0f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_EQ, 1, 2, 4,  "EQ POS",  0.0f,   0.0f,  1.0f, 1.0f, AX_FMT_ENUM, false, k_eq_pos, 2);

    set_param(AX_BLOCK_EQ, 2, 0, 6,  "BFREQ", 305.0f,  75.0f, 600.0f, 15.0f, AX_FMT_HZ, false, NULL, 0);
    set_param(AX_BLOCK_EQ, 2, 1, 8,  "MFREQ", 750.0f, 150.0f,5000.0f, 50.0f, AX_FMT_HZ, false, NULL, 0);
    set_param(AX_BLOCK_EQ, 2, 2, 12, "TFREQ",2000.0f,1000.0f,4000.0f,100.0f, AX_FMT_HZ, false, NULL, 0);

    /* CAB block (2 subpages: IR/Bypass + Cut/DC) */
    set_param(AX_BLOCK_CAB, 0, 0, AX_PARAM_NONE, "CAB IR", 0.0f, 0.0f, 3.0f, 1.0f, AX_FMT_ENUM, false, k_cab_irs, 4);
    set_param(AX_BLOCK_CAB, 0, 1, 16, "CAB BYP", 0.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);
    set_param(AX_BLOCK_CAB, 0, 2, 15, "OUTPUT",  0.0f,-15.0f, 15.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);

    set_param(AX_BLOCK_CAB, 1, 0, 48, "LOCUT",  120.0f, 20.0f,2000.0f,20.0f, AX_FMT_HZ,   false, NULL, 0);
    set_param(AX_BLOCK_CAB, 1, 1, 49, "HICUT", 6500.0f,800.0f,20000.0f,250.0f,AX_FMT_HZ,  false, NULL, 0);
    set_param(AX_BLOCK_CAB, 1, 2, 20, "DC BLK",   1.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);

    /* DELAY block (40..=55) */
    set_param(AX_BLOCK_DELAY, 0, 0, 47, "MIX",   28.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 0, 1, 43, "TIME", 375.0f,  1.0f,2500.0f, 10.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 0, 2, 46, "FDBK",  35.0f,  0.0f, 110.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);

    set_param(AX_BLOCK_DELAY, 1, 0, 41, "MODE",   1.0f,  0.0f,   4.0f,  1.0f, AX_FMT_ENUM, false, k_dly_modes, 5);
    set_param(AX_BLOCK_DELAY, 1, 1, 51, "MOD",   20.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 1, 2, 55, "TRAILS", 1.0f,  0.0f,   1.0f,  1.0f, AX_FMT_BOOL, false, NULL, 0);

    set_param(AX_BLOCK_DELAY, 2, 0, 48, "LOCUT",120.0f, 20.0f,2000.0f, 20.0f, AX_FMT_HZ,   false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 2, 1, 49, "HICUT",6500.0f,800.0f,20000.0f,200.0f,AX_FMT_HZ,  false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 2, 2, 54, "WIDTH",100.0f,  0.0f, 100.0f,  5.0f, AX_FMT_PCT,  false, NULL, 0);

    /* REVERB block (56..=75) */
    set_param(AX_BLOCK_REVERB, 0, 0, 59, "MIX",   24.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 0, 1, 61, "DECAY", 45.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 0, 2, 57, "MODE",   1.0f,  0.0f,   3.0f,  1.0f, AX_FMT_ENUM, false, k_rvb_modes, 4);

    set_param(AX_BLOCK_REVERB, 1, 0, 62, "SIZE",  60.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 1, 1, 58, "ERA",    2.0f,  0.0f,   2.0f,  1.0f, AX_FMT_ENUM, false, k_rvb_eras, 3);
    set_param(AX_BLOCK_REVERB, 1, 2, 74, "FREEZE", 0.0f,  0.0f,   1.0f,  1.0f, AX_FMT_BOOL, false, NULL, 0);

    set_param(AX_BLOCK_REVERB, 2, 0, 60, "PREDLY",20.0f,  0.0f, 200.0f,  5.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 2, 1, 66, "DAMP",6000.0f,1000.0f,20000.0f,250.0f,AX_FMT_HZ,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 2, 2, 75, "TRAILS", 1.0f,  0.0f,   1.0f,  1.0f, AX_FMT_BOOL, false, NULL, 0);
}

void AX_draw_boot_splash(void)
{
    glcd_t *disp = hardware_glcds(0);
    glcd_clear(disp, GLCD_WHITE);

    /* Outer amp-head chassis frame */
    glcd_rect(disp, 1, 1, 126, 62, GLCD_BLACK);

    /* Left & right geometric AIDA-X triangle motifs */
    glcd_line(disp, 4, 4, 24, 4, GLCD_BLACK);
    glcd_line(disp, 4, 4, 14, 22, GLCD_BLACK);
    glcd_line(disp, 24, 4, 14, 22, GLCD_BLACK);
    glcd_line(disp, 4, 22, 14, 22, GLCD_BLACK);
    glcd_line(disp, 4, 4, 4, 22, GLCD_BLACK);

    glcd_line(disp, 103, 4, 123, 4, GLCD_BLACK);
    glcd_line(disp, 103, 4, 113, 22, GLCD_BLACK);
    glcd_line(disp, 123, 4, 113, 22, GLCD_BLACK);
    glcd_line(disp, 113, 22, 123, 22, GLCD_BLACK);
    glcd_line(disp, 123, 4, 123, 22, GLCD_BLACK);

    /* Inverted AX emblem badge in top center */
    draw_text_centered(disp, 44, 40, 9, "A X", Terminal7x8, GLCD_BLACK);
    glcd_rect_invert(disp, 44, 5, 40, 16);

    /* Main brand title + tagline */
    draw_text_centered(disp, 2, 124, 26, "AIDA-X OS", Terminal7x8, GLCD_BLACK);
    glcd_hline(disp, 14, 37, 100, GLCD_BLACK);
    draw_text_centered(disp, 2, 124, 41, "AI CRAFTED TONE", Terminal5x7, GLCD_BLACK);

    /* Hardware target + firmware hash footer */
    glcd_text(disp, 6, 55, "MOD DWARF", Terminal3x5, GLCD_BLACK);
    glcd_text(disp, 80, 55, VERSION_HASH, Terminal3x5, GLCD_BLACK);
    glcd_rect_invert(disp, 2, 53, 124, 9);

    glcd_update(disp);

    /* Acid-Lime pilot LED on boot */
    ledz_on(hardware_leds(AX_LED_MOD), GREEN);
}

static void draw_encoder_cell(glcd_t *disp, uint8_t col, const ax_param_t *p)
{
    static const uint8_t col_x[3] = { 2, 44, 86 };
    const uint8_t x = col_x[col];
    const uint8_t y = 12;
    const uint8_t w = 40;
    const uint8_t h = 34;

    if (p->fmt == AX_FMT_LOCKED) {
        for (uint8_t px = x; px < x + w; px += 3) {
            glcd_set_pixel(disp, px, y, GLCD_BLACK);
            glcd_set_pixel(disp, px, (uint8_t)(y + h - 1), GLCD_BLACK);
        }
        draw_text_centered(disp, x, w, (uint8_t)(y + 4), p->label, Terminal3x5, GLCD_BLACK);
        draw_text_centered(disp, x, w, (uint8_t)(y + 18), "---", Terminal5x7, GLCD_BLACK);
        return;
    }

    glcd_rect(disp, x, y, w, h, GLCD_BLACK);
    draw_text_centered(disp, (uint8_t)(x + 1), (uint8_t)(w - 2), (uint8_t)(y + 3), p->label, Terminal3x5, GLCD_BLACK);

    const uint8_t gx = (uint8_t)(x + 4);
    const uint8_t gy = (uint8_t)(y + 12);
    const uint8_t gw = 32;
    const uint8_t gh = 7;
    glcd_rect(disp, gx, gy, gw, gh, GLCD_BLACK);

    float span = p->max_val - p->min_val;
    float norm = (span > 0.0001f) ? (p->value - p->min_val) / span : 0.0f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;

    if (p->bipolar) {
        uint8_t mid = (uint8_t)(gx + gw / 2);
        glcd_vline(disp, mid, (uint8_t)(gy - 1), (uint8_t)(gh + 2), GLCD_BLACK);
        uint8_t pos = (uint8_t)(gx + 1 + (uint8_t)(norm * (float)(gw - 2) + 0.5f));
        if (pos >= mid) {
            uint8_t fw = (uint8_t)(pos - mid);
            if (fw > 0)
                glcd_rect_fill(disp, mid, (uint8_t)(gy + 2), fw, (uint8_t)(gh - 4), GLCD_BLACK);
        } else {
            uint8_t fw = (uint8_t)(mid - pos);
            if (fw > 0)
                glcd_rect_fill(disp, pos, (uint8_t)(gy + 2), fw, (uint8_t)(gh - 4), GLCD_BLACK);
        }
    } else {
        uint8_t fw = (uint8_t)(norm * (float)(gw - 2) + 0.5f);
        if (fw > 0)
            glcd_rect_fill(disp, (uint8_t)(gx + 1), (uint8_t)(gy + 2), fw, (uint8_t)(gh - 4), GLCD_BLACK);
    }

    char val_buf[16];
    format_param_value(p, val_buf, sizeof(val_buf));
    draw_text_centered(disp, (uint8_t)(x + 1), (uint8_t)(w - 2), (uint8_t)(y + 23), val_buf, Terminal5x7, GLCD_BLACK);

    /* Fine-step mode badge in top-right corner of cell */
    if (g_fine_mode[col] && p->fmt != AX_FMT_BOOL && p->fmt != AX_FMT_ENUM) {
        glcd_text(disp, (uint8_t)(x + w - 6), (uint8_t)(y + 2), "F", Terminal3x5, GLCD_BLACK);
    }
}

static void draw_signal_chain_strip(glcd_t *disp)
{
    for (uint8_t i = 0; i < AX_BLOCK_COUNT; i++) {
        uint8_t x = (uint8_t)(1 + i * 21);
        uint8_t w = 20;
        bool focused = (i == (uint8_t)g_active_block);
        bool enabled = g_block_enabled[i];

        draw_text_centered(disp, x, w, 48, k_block_short[i], Terminal3x5, GLCD_BLACK);
        if (focused && enabled) {
            glcd_rect_invert(disp, x, 47, w, 7);
        } else if (focused && !enabled) {
            /* Distinct outline box for focused + bypassed block (never looks active) */
            glcd_rect(disp, x, 47, w, 7, GLCD_BLACK);
        } else if (enabled) {
            glcd_hline(disp, (uint8_t)(x + 3), 54, (uint8_t)(w - 6), GLCD_BLACK);
        }
    }
}

static void draw_footswitch_footer(glcd_t *disp)
{
    struct {
        const char *tag;
        bool active;
    } slots[3] = {
        { g_global_bypass ? "A:BYPASS" : "A:ACTIVE", !g_global_bypass },
        { "B:DELAY",  g_block_enabled[AX_BLOCK_DELAY] },
        { "C:REVERB", g_block_enabled[AX_BLOCK_REVERB] }
    };

    for (uint8_t i = 0; i < 3; i++) {
        uint8_t x = (uint8_t)(1 + i * 42);
        uint8_t w = 41;
        draw_text_centered(disp, x, w, 57, slots[i].tag, Terminal3x5, GLCD_BLACK);
        if (slots[i].active) {
            glcd_rect_invert(disp, x, 56, w, 8);
        } else {
            glcd_rect(disp, x, 56, w, 8, GLCD_BLACK);
        }
    }
}

static void draw_tuner_screen(glcd_t *disp)
{
    glcd_clear(disp, GLCD_WHITE);

    glcd_text(disp, 3, 1, "AIDA-X TUNER", Terminal5x7, GLCD_BLACK);
    glcd_text(disp, 96, 1, g_tuner_mute ? "MUTE" : "LIVE", Terminal5x7, GLCD_BLACK);
    glcd_rect_invert(disp, 0, 0, 128, 10);

    glcd_rect(disp, 44, 14, 40, 18, GLCD_BLACK);
    draw_text_centered(disp, 44, 40, 19, g_tuner_note, Terminal7x8, GLCD_BLACK);

    char cents_buf[12];
    if (g_tuner_cents > 0)
        snprintf(cents_buf, sizeof(cents_buf), "+%dc", g_tuner_cents);
    else
        snprintf(cents_buf, sizeof(cents_buf), "%dc", g_tuner_cents);
    glcd_text(disp, 4, 20, cents_buf, Terminal5x7, GLCD_BLACK);

    char ref_buf[12];
    snprintf(ref_buf, sizeof(ref_buf), "%uHz", (unsigned)g_tuner_ref_hz);
    glcd_text(disp, 92, 20, ref_buf, Terminal5x7, GLCD_BLACK);

    const uint8_t bx = 8;
    const uint8_t by = 38;
    const uint8_t bw = 112;
    const uint8_t mid = (uint8_t)(bx + bw / 2);
    glcd_hline(disp, bx, (uint8_t)(by + 4), bw, GLCD_BLACK);
    glcd_vline(disp, bx, by, 9, GLCD_BLACK);
    glcd_vline(disp, (uint8_t)(bx + bw - 1), by, 9, GLCD_BLACK);

    glcd_vline(disp, mid, (uint8_t)(by - 2), 13, GLCD_BLACK);
    glcd_rect_fill(disp, (uint8_t)(mid - 2), (uint8_t)(by + 2), 5, 5, GLCD_BLACK);

    int32_t offset = ((int32_t)g_tuner_cents * (int32_t)(bw / 2 - 4)) / 50;
    uint8_t nx = (uint8_t)((int32_t)mid + offset);
    glcd_rect_fill(disp, (uint8_t)(nx - 2), (uint8_t)(by - 1), 5, 11, GLCD_BLACK);

    bool locked = (g_tuner_cents >= -2 && g_tuner_cents <= 2);
    if (locked) {
        glcd_rect_invert(disp, 44, 14, 40, 18);
    }
    /* Always keep exit/mute hint visible even when locked in tune */
    draw_text_centered(disp, 0, 128, 55, locked ? "IN TUNE  A+B:EXIT" : "A+B:EXIT  K1:MUTE", Terminal3x5, GLCD_BLACK);

    glcd_update(disp);
}

static void draw_rig_nav_screen(glcd_t *disp)
{
    glcd_clear(disp, GLCD_WHITE);

    glcd_text(disp, 3, 1, "RIG SELECT", Terminal5x7, GLCD_BLACK);
    glcd_text(disp, 98, 2, "B+C", Terminal3x5, GLCD_BLACK);
    glcd_rect_invert(disp, 0, 0, 128, 10);

    char idx_buf[8];
    snprintf(idx_buf, sizeof(idx_buf), "RIG %02u", (unsigned)g_rig_index);
    draw_text_centered(disp, 4, 120, 18, idx_buf, Terminal5x7, GLCD_BLACK);
    glcd_rect(disp, 4, 28, 120, 18, GLCD_BLACK);
    draw_text_centered(disp, 6, 116, 33, g_rig_name, Terminal5x7, GLCD_BLACK);

    draw_text_centered(disp, 0, 128, 55, "B:PREV  C:NEXT  A:EXIT", Terminal3x5, GLCD_BLACK);
    glcd_update(disp);
}

static void draw_corner_brackets(glcd_t *disp, uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    const uint8_t t = 4;
    const uint8_t rx = (uint8_t)(x + w - 1);
    const uint8_t by = (uint8_t)(y + h - 1);
    /* Top-left */
    glcd_hline(disp, x, y, t, GLCD_BLACK);
    glcd_vline(disp, x, y, t, GLCD_BLACK);
    /* Top-right */
    glcd_hline(disp, (uint8_t)(rx - t + 1), y, t, GLCD_BLACK);
    glcd_vline(disp, rx, y, t, GLCD_BLACK);
    /* Bottom-left */
    glcd_hline(disp, x, by, t, GLCD_BLACK);
    glcd_vline(disp, x, (uint8_t)(by - t + 1), t, GLCD_BLACK);
    /* Bottom-right */
    glcd_hline(disp, (uint8_t)(rx - t + 1), by, t, GLCD_BLACK);
    glcd_vline(disp, rx, (uint8_t)(by - t + 1), t, GLCD_BLACK);
}

static void ax_led_set(uint8_t led_id, uint8_t color)
{
    ledz_t *led = hardware_leds(led_id);
    /* Always clear all 3 RGB channels first so previous color bits never bleed */
    ledz_off(led, WHITE);
    ledz_on(led, color);
}

static void ax_led_clear(uint8_t led_id)
{
    ledz_off(hardware_leds(led_id), WHITE);
}

static void draw_chain_arrow(glcd_t *disp, uint8_t x, uint8_t cy)
{
    /* Crisp 3px-wide right-pointing chevron '>' (unmistakable signal direction) */
    glcd_hline(disp, x, (uint8_t)(cy - 2), 1, GLCD_BLACK);
    glcd_hline(disp, (uint8_t)(x + 1), (uint8_t)(cy - 1), 1, GLCD_BLACK);
    glcd_hline(disp, (uint8_t)(x + 2), cy, 1, GLCD_BLACK);
    glcd_hline(disp, (uint8_t)(x + 1), (uint8_t)(cy + 1), 1, GLCD_BLACK);
    glcd_hline(disp, x, (uint8_t)(cy + 2), 1, GLCD_BLACK);
}

static void draw_block_picker_screen(glcd_t *disp)
{
    glcd_clear(disp, GLCD_WHITE);

    char pos_buf[12];
    snprintf(pos_buf, sizeof(pos_buf), "R%02u %u/%u",
             (unsigned)g_rig_index,
             (unsigned)(g_picker_cursor + 1),
             (unsigned)AX_BLOCK_COUNT);
    glcd_text(disp, 3, 1, "SIGNAL CHAIN", Terminal5x7, GLCD_BLACK);
    glcd_text(disp, 96, 2, pos_buf, Terminal3x5, GLCD_BLACK);
    glcd_rect_invert(disp, 0, 0, 128, 10);

    for (uint8_t i = 0; i < AX_BLOCK_COUNT; i++) {
        uint8_t col = (uint8_t)(i % 3);
        uint8_t row = (uint8_t)(i / 3);
        uint8_t x = (uint8_t)(1 + col * 43);
        uint8_t y = (uint8_t)(13 + row * 22);
        uint8_t w = 39;
        uint8_t h = 18;
        bool focused = (i == (uint8_t)g_picker_cursor);
        bool enabled = g_block_enabled[i];
        bool is_current = (i == (uint8_t)g_active_block);

        draw_text_centered(disp, x, w, (uint8_t)(y + 2), k_block_full[i], Terminal5x7, GLCD_BLACK);
        draw_text_centered(disp, x, w, (uint8_t)(y + 11), enabled ? "ON" : "BYP", Terminal3x5, GLCD_BLACK);

        /* Subtle 2x2 corner dot marks the currently open block when browsing away */
        if (is_current && !focused) {
            glcd_rect_fill(disp, (uint8_t)(x + 2), (uint8_t)(y + 2), 2, 2, GLCD_BLACK);
        }

        if (focused && enabled) {
            /* Focused + ON: solid inverted card */
            glcd_rect_invert(disp, x, y, w, h);
        } else if (focused && !enabled) {
            /* Focused + BYP: inverted title bar + open corner brackets so BYP stays obvious */
            glcd_rect_invert(disp, x, y, w, 10);
            draw_corner_brackets(disp, x, y, w, h);
        } else if (enabled) {
            glcd_rect(disp, x, y, w, h, GLCD_BLACK);
        } else {
            draw_corner_brackets(disp, x, y, w, h);
        }

        /* Draw right-pointing chevron between blocks in each row */
        if (col < 2) {
            draw_chain_arrow(disp, (uint8_t)(x + w + 1), (uint8_t)(y + h / 2));
        }
    }

    /* Row-to-row signal-flow bridge between row 0 (EQ) and row 1 (CAB) */
    glcd_vline(disp, 106, 31, 2, GLCD_BLACK);
    glcd_hline(disp, 20, 33, 87, GLCD_BLACK);
    glcd_vline(disp, 20, 33, 2, GLCD_BLACK);

    draw_text_centered(disp, 0, 128, 57, "K1:OPEN  K2:BYP  K3:RIG/EXIT", Terminal3x5, GLCD_BLACK);
    glcd_update(disp);
}

void AX_update_leds(void)
{
    if (g_tuner_active) {
        bool locked = (g_tuner_cents >= -2 && g_tuner_cents <= 2);
        ax_led_set(AX_LED_MOD, locked ? GREEN : YELLOW);
        ax_led_set(AX_LED_FOOT_A, g_tuner_mute ? RED : GREEN);
        ax_led_clear(AX_LED_FOOT_B);
        ax_led_clear(AX_LED_FOOT_C);
        ax_led_clear(AX_LED_KNOB_1);
        ax_led_clear(AX_LED_KNOB_2);
        ax_led_clear(AX_LED_KNOB_3);
        return;
    }

    /* MOD Pilot LED: Red on clip or global bypass, steady Acid-Lime when processing */
    if (g_meter_clip || g_global_bypass)
        ax_led_set(AX_LED_MOD, RED);
    else
        ax_led_set(AX_LED_MOD, GREEN);

    if (g_block_picker_open) {
        /* Picker LEDs: K1=focused block color, K2=ON(GREEN)/BYP(RED), K3=RIG(WHITE) */
        ax_led_set(AX_LED_KNOB_1, k_block_led_color[g_picker_cursor]);
        ax_led_set(AX_LED_KNOB_2, g_block_enabled[g_picker_cursor] ? GREEN : RED);
        ax_led_set(AX_LED_KNOB_3, WHITE);
    } else {
        uint8_t blk_col = k_block_led_color[g_active_block];
        for (uint8_t i = 0; i < 3; i++) {
            if (g_params[g_active_block][g_active_subpage][i].fmt == AX_FMT_LOCKED || !g_block_enabled[g_active_block])
                ax_led_clear((uint8_t)(AX_LED_KNOB_1 + i));
            else
                ax_led_set((uint8_t)(AX_LED_KNOB_1 + i), blk_col);
        }
    }

    if (!g_global_bypass)
        ax_led_set(AX_LED_FOOT_A, GREEN);
    else
        ax_led_clear(AX_LED_FOOT_A);

    if (g_block_enabled[AX_BLOCK_DELAY])
        ax_led_set(AX_LED_FOOT_B, CYAN);
    else
        ax_led_clear(AX_LED_FOOT_B);

    if (g_block_enabled[AX_BLOCK_REVERB])
        ax_led_set(AX_LED_FOOT_C, MAGENTA);
    else
        ax_led_clear(AX_LED_FOOT_C);
}

void AX_print_screen(void)
{
    if (naveg_get_current_mode() != MODE_CONTROL)
        return;

    glcd_t *disp = hardware_glcds(0);

    if (g_tuner_active) {
        draw_tuner_screen(disp);
        AX_update_leds();
        return;
    }

    if (g_rig_nav_open) {
        draw_rig_nav_screen(disp);
        AX_update_leds();
        return;
    }

    if (g_block_picker_open) {
        draw_block_picker_screen(disp);
        AX_update_leds();
        return;
    }

    glcd_clear(disp, GLCD_WHITE);

    /* Top bar (y=0..9): Inverted rig title + BYP tag or mini I/O meters + subpage pips */
    char hdr[20];
    snprintf(hdr, sizeof(hdr), "%02u %.11s", (unsigned)g_rig_index, g_rig_name);
    glcd_text(disp, 2, 1, hdr, Terminal5x7, GLCD_BLACK);

    if (!g_block_enabled[g_active_block]) {
        glcd_text(disp, 92, 2, "BYP", Terminal3x5, GLCD_BLACK);
    } else {
        uint8_t in_h = (uint8_t)((g_meter_in_pct * 6u) / 100u);
        uint8_t out_h = (uint8_t)((g_meter_out_pct * 6u) / 100u);
        if (in_h > 0)
            glcd_rect_fill(disp, 96, (uint8_t)(8 - in_h), 3, in_h, GLCD_BLACK);
        if (out_h > 0)
            glcd_rect_fill(disp, 100, (uint8_t)(8 - out_h), 3, out_h, GLCD_BLACK);
    }

    /* Subpage pips (only as many as this block actually uses) */
    uint8_t sub_cnt = k_block_subpages[g_active_block];
    for (uint8_t s = 0; s < sub_cnt; s++) {
        uint8_t px = (uint8_t)(108 + s * 6);
        if (s == g_active_subpage)
            glcd_rect_fill(disp, px, 2, 4, 6, GLCD_BLACK);
        else
            glcd_rect(disp, px, 2, 4, 6, GLCD_BLACK);
    }
    glcd_rect_invert(disp, 0, 0, 128, 10);

    for (uint8_t c = 0; c < 3; c++) {
        draw_encoder_cell(disp, c, &g_params[g_active_block][g_active_subpage][c]);
    }

    draw_signal_chain_strip(disp);
    draw_footswitch_footer(disp);

    glcd_update(disp);
    AX_update_leds();
}

void AX_close_overlays(void)
{
    if (g_tuner_active) {
        g_tuner_active = false;
        ax_emit_tuner(false, g_tuner_mute);
    }
    g_block_picker_open = false;
    g_rig_nav_open = false;
}

void AX_set_state(void)
{
    AX_print_screen();
}

static void adjust_param(uint8_t encoder, int8_t dir)
{
    if (encoder >= 3)
        return;

    if (g_tuner_active) {
        int16_t c = (int16_t)g_tuner_cents + (int16_t)dir * 2;
        if (c < -50) c = -50;
        if (c > 50)  c = 50;
        g_tuner_cents = (int8_t)c;
        AX_print_screen();
        return;
    }

    if (g_rig_nav_open) {
        AX_next_rig(dir);
        return;
    }

    if (g_block_picker_open) {
        if (encoder == 0) {
            /* K1 turn: non-destructive cursor scroll through all 6 blocks */
            int8_t next = (int8_t)g_picker_cursor + dir;
            if (next < 0) next = AX_BLOCK_COUNT - 1;
            if (next >= AX_BLOCK_COUNT) next = 0;
            g_picker_cursor = (ax_block_t)next;
            AX_print_screen();
        } else if (encoder == 1) {
            /* K2 turn: CW = ON, CCW = BYP for the focused block */
            bool enable = (dir > 0);
            if (g_block_enabled[g_picker_cursor] != enable) {
                g_block_enabled[g_picker_cursor] = enable;
                ax_emit_bypass((uint8_t)g_picker_cursor, enable);
                AX_print_screen();
            }
        } else {
            /* K3 turn: switch active Rig directly from Signal Chain */
            AX_next_rig(dir);
        }
        return;
    }

    if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0 && encoder == 0) {
        /* Pot 1 on AMP Page 1 steps through real neural models on the Dwarf */
        ax_emit_model_step(dir);
        return;
    }

    ax_param_t *p = &g_params[g_active_block][g_active_subpage][encoder];
    if (p->fmt == AX_FMT_LOCKED)
        return;

    /* Dynamic acceleration (4x on fast turn) or Fine mode (0.2x) for continuous params */
    float step = p->step;
    if (p->fmt != AX_FMT_BOOL && p->fmt != AX_FMT_ENUM) {
        TickType_t now = xTaskGetTickCount();
        if (g_fine_mode[encoder]) {
            step = p->step * 0.2f;
            if (step < 0.01f) step = 0.01f;
        } else if (g_last_enc_dir[encoder] == dir &&
                   (now - g_last_enc_tick[encoder]) < pdMS_TO_TICKS(60)) {
            step = p->step * 4.0f;
        }
        g_last_enc_tick[encoder] = now;
        g_last_enc_dir[encoder] = dir;
    }

    float v = p->value + (float)dir * step;
    if (v < p->min_val) v = p->min_val;
    if (v > p->max_val) v = p->max_val;
    p->value = v;

    if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0 && encoder == 2) {
        if (g_amp_pot3_input)
            g_amp_input_param.value = v;
        else
            g_amp_output_param.value = v;
    }

    ax_emit_param(p->param_id, p->value);
    AX_print_screen();
}

void AX_enc_up(uint8_t encoder)
{
    adjust_param(encoder, 1);
}

void AX_enc_down(uint8_t encoder)
{
    adjust_param(encoder, -1);
}

static void picker_toggle_focused_bypass(void)
{
    g_block_enabled[g_picker_cursor] = !g_block_enabled[g_picker_cursor];
    ax_emit_bypass((uint8_t)g_picker_cursor, g_block_enabled[g_picker_cursor]);
    AX_update_leds();
    AX_print_screen();
}

void AX_enc_enter(uint8_t encoder)
{
    if (encoder >= 3)
        return;

    if (g_tuner_active) {
        if (encoder == 0) {
            g_tuner_mute = !g_tuner_mute;
            ax_emit_tuner(g_tuner_active, g_tuner_mute);
            AX_print_screen();
        }
        return;
    }

    if (g_rig_nav_open) {
        g_rig_nav_open = false;
        AX_print_screen();
        return;
    }

    if (g_block_picker_open) {
        if (encoder == 0) {
            /* K1 Push: commit cursor and open the focused block */
            g_active_block = g_picker_cursor;
            g_active_subpage = 0;
            g_block_picker_open = false;
            AX_print_screen();
        } else if (encoder == 1) {
            /* K2 Push: toggle bypass on the focused block */
            picker_toggle_focused_bypass();
        } else {
            /* K3 Push: cancel and return to previously active block */
            g_block_picker_open = false;
            AX_print_screen();
        }
        return;
    }

    ax_param_t *p = &g_params[g_active_block][g_active_subpage][encoder];
    if (p->fmt == AX_FMT_LOCKED)
        return;

    if (naveg_is_shift_held()) {
        /* Safe Shift + Push resets parameter to canonical default */
        naveg_consume_shift();
        p->value = p->def_val;
        if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0 && encoder == 2) {
            if (g_amp_pot3_input)
                g_amp_input_param.value = p->def_val;
            else
                g_amp_output_param.value = p->def_val;
        }
        g_fine_mode[encoder] = false;
        ax_emit_param(p->param_id, p->value);
        AX_print_screen();
        return;
    }

    if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0 && encoder == 0) {
        /* Pot 1 Push on AMP Page 1 advances to next neural model */
        ax_emit_model_step(1);
        return;
    }

    if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0 && encoder == 2) {
        /* Pot 3 Push on AMP Page 1 toggles between OUTPUT and INPUT trim */
        g_amp_pot3_input = !g_amp_pot3_input;
        g_fine_mode[2] = false;
        sync_amp_pot3_slot();
        AX_print_screen();
        return;
    }

    if (p->fmt == AX_FMT_BOOL) {
        p->value = (p->value >= 0.5f) ? 0.0f : 1.0f;
        ax_emit_param(p->param_id, p->value);
    } else if (p->fmt == AX_FMT_ENUM && p->enum_count > 0) {
        int next = ((int)(p->value + 0.5f) + 1) % (int)p->enum_count;
        p->value = (float)next;
        ax_emit_param(p->param_id, p->value);
    } else {
        /* Safe Single Push toggles FINE step mode (never wipes live tone) */
        g_fine_mode[encoder] = !g_fine_mode[encoder];
    }
    AX_print_screen();
}

void AX_button_pressed(uint8_t button)
{
    if (g_tuner_active) {
        g_tuner_active = false;
        ax_emit_tuner(false, g_tuner_mute);
        AX_print_screen();
        return;
    }

    if (g_rig_nav_open) {
        g_rig_nav_open = false;
        AX_print_screen();
        return;
    }

    if (g_block_picker_open) {
        /* Consistent exit: subpage buttons close Signal Chain without mutating active block */
        g_block_picker_open = false;
        AX_print_screen();
        return;
    }

    if (button < k_block_subpages[g_active_block]) {
        g_active_subpage = button;
        AX_print_screen();
    }
}

void AX_foot_change(uint8_t foot, uint8_t pressed)
{
    if (foot >= 3)
        return;

    /* Dwarf mapping: foot 2 = Footswitch A, foot 0 = Footswitch B, foot 1 = Footswitch C */
    g_foot_held[foot] = (pressed != 0);

    if (pressed) {
        /* Check two-switch chords on press: A+B -> Tuner, B+C -> Rig Nav */
        if (g_foot_held[2] && g_foot_held[0]) {
            g_foot_chord_used = true;
            g_rig_nav_open = false;
            AX_toggle_tuner();
            return;
        }
        if (g_foot_held[0] && g_foot_held[1]) {
            g_foot_chord_used = true;
            if (g_tuner_active) {
                g_tuner_active = false;
                ax_emit_tuner(false, g_tuner_mute);
            }
            g_block_picker_open = false;
            g_rig_nav_open = !g_rig_nav_open;
            AX_print_screen();
            return;
        }
        return;
    }

    /* On release: if a chord was used, swallow single-switch action until all released */
    if (g_foot_chord_used) {
        if (!g_foot_held[0] && !g_foot_held[1] && !g_foot_held[2]) {
            g_foot_chord_used = false;
        }
        return;
    }

    if (g_tuner_active) {
        g_tuner_active = false;
        ax_emit_tuner(false, g_tuner_mute);
        AX_print_screen();
        return;
    }

    if (g_rig_nav_open) {
        if (foot == 0) {
            AX_next_rig(-1);
        } else if (foot == 1) {
            AX_next_rig(1);
        } else if (foot == 2) {
            g_rig_nav_open = false;
            AX_print_screen();
        }
        return;
    }

    if (foot == 2) {
        g_global_bypass = !g_global_bypass;
        ax_emit_bypass(255, !g_global_bypass);
    } else if (foot == 0) {
        g_block_enabled[AX_BLOCK_DELAY] = !g_block_enabled[AX_BLOCK_DELAY];
        ax_emit_bypass(AX_BLOCK_DELAY, g_block_enabled[AX_BLOCK_DELAY]);
    } else if (foot == 1) {
        g_block_enabled[AX_BLOCK_REVERB] = !g_block_enabled[AX_BLOCK_REVERB];
        ax_emit_bypass(AX_BLOCK_REVERB, g_block_enabled[AX_BLOCK_REVERB]);
    }
    AX_print_screen();
}

void AX_shift_pressed(void)
{
    if (g_tuner_active) {
        g_tuner_active = false;
        ax_emit_tuner(false, g_tuner_mute);
        AX_print_screen();
        return;
    }
    if (g_rig_nav_open) {
        g_rig_nav_open = false;
        AX_print_screen();
        return;
    }
    g_block_picker_open = !g_block_picker_open;
    if (g_block_picker_open) {
        g_picker_cursor = g_active_block;
    }
    AX_print_screen();
}

void AX_toggle_tuner(void)
{
    g_tuner_active = !g_tuner_active;
    g_block_picker_open = false;
    g_rig_nav_open = false;
    g_foot_chord_used = true;
    ax_emit_tuner(g_tuner_active, g_tuner_mute);
    AX_print_screen();
}

void AX_toggle_rig_nav(void)
{
    if (g_tuner_active) {
        g_tuner_active = false;
        ax_emit_tuner(false, g_tuner_mute);
    }
    g_block_picker_open = false;
    g_rig_nav_open = !g_rig_nav_open;
    g_foot_chord_used = true;
    AX_print_screen();
}

void AX_next_rig(int8_t delta)
{
    ax_emit_rig_step(delta);
}

static void sync_param_value(uint16_t id, float val)
{
    bool visible_changed = false;
    bool led_changed = false;

    /* Sync block & global bypass states (0.0 = active/enabled, 1.0 = bypassed) */
    if (id == 17) {
        bool bypassed = (val >= 0.5f);
        if (g_global_bypass != bypassed) {
            g_global_bypass = bypassed;
            g_block_enabled[AX_BLOCK_AMP] = !bypassed;
            visible_changed = true;
            led_changed = true;
        }
    } else {
        int8_t byp_block = -1;
        if (id == 24)      byp_block = AX_BLOCK_GATE;
        else if (id == 2)  byp_block = AX_BLOCK_AMP;
        else if (id == 3)  byp_block = AX_BLOCK_EQ;
        else if (id == 16) byp_block = AX_BLOCK_CAB;
        else if (id == 40) byp_block = AX_BLOCK_DELAY;
        else if (id == 56) byp_block = AX_BLOCK_REVERB;

        if (byp_block >= 0) {
            bool enabled = (val < 0.5f);
            if (g_block_enabled[byp_block] != enabled) {
                g_block_enabled[byp_block] = enabled;
                visible_changed = true;
                led_changed = true;
            }
        }
    }

    /* Keep dual-function AMP Pot 3 backing params (INPUT id=1, OUTPUT id=15) in sync */
    if (id == 1) {
        if (val < g_amp_input_param.min_val) val = g_amp_input_param.min_val;
        if (val > g_amp_input_param.max_val) val = g_amp_input_param.max_val;
        g_amp_input_param.value = val;
        if (g_amp_pot3_input) {
            sync_amp_pot3_slot();
            if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0)
                visible_changed = true;
        }
    } else if (id == 15) {
        if (val < g_amp_output_param.min_val) val = g_amp_output_param.min_val;
        if (val > g_amp_output_param.max_val) val = g_amp_output_param.max_val;
        g_amp_output_param.value = val;
        if (!g_amp_pot3_input) {
            sync_amp_pot3_slot();
            if (g_active_block == AX_BLOCK_AMP && g_active_subpage == 0)
                visible_changed = true;
        }
    }

    for (uint8_t b = 0; b < AX_BLOCK_COUNT; b++) {
        for (uint8_t s = 0; s < 3; s++) {
            for (uint8_t e = 0; e < 3; e++) {
                ax_param_t *p = &g_params[b][s][e];
                if (p->param_id == id) {
                    if (val < p->min_val) val = p->min_val;
                    if (val > p->max_val) val = p->max_val;
                    p->value = val;
                    if (b == (uint8_t)g_active_block && s == g_active_subpage)
                        visible_changed = true;
                }
            }
        }
    }
    if (led_changed)
        AX_update_leds();
    if (visible_changed && !g_tuner_active && (!g_block_picker_open || led_changed))
        AX_print_screen();
}

static void apply_model_input_size(uint8_t input_size)
{
    for (uint8_t b = 0; b < AX_BLOCK_COUNT; b++) {
        for (uint8_t s = 0; s < 3; s++) {
            for (uint8_t e = 0; e < 3; e++) {
                ax_param_t *p = &g_params[b][s][e];
                if (p->param_id == 18) {
                    p->fmt = (input_size >= 2) ? p->base_fmt : AX_FMT_LOCKED;
                } else if (p->param_id == 19) {
                    p->fmt = (input_size >= 3) ? p->base_fmt : AX_FMT_LOCKED;
                }
            }
        }
    }
    if (!g_tuner_active && !g_block_picker_open)
        AX_print_screen();
}

void AX_handle_message(const char *msg)
{
    if (!msg)
        return;

    if (strncmp(msg, "ax_rig ", 7) == 0) {
        const char *p = msg + 7;
        unsigned idx = (unsigned)atoi(p);
        const char *sp = strchr(p, ' ');
        if (idx > 0 && idx < 100)
            g_rig_index = (uint8_t)idx;
        if (sp && sp[1] != '\0') {
            strncpy(g_rig_name, sp + 1, sizeof(g_rig_name) - 1);
            g_rig_name[sizeof(g_rig_name) - 1] = '\0';
        }
        AX_print_screen();
    } else if (strncmp(msg, "ax_sv ", 6) == 0) {
        const char *p = msg + 6;
        unsigned id = (unsigned)atoi(p);
        const char *sp = strchr(p, ' ');
        if (sp) {
            float val = (float)atof(sp + 1);
            sync_param_value((uint16_t)id, val);
        }
    } else if (strncmp(msg, "ax_mn ", 6) == 0) {
        const char *name = msg + 6;
        if (name[0] != '\0') {
            strncpy(g_model_name, name, sizeof(g_model_name) - 1);
            g_model_name[sizeof(g_model_name) - 1] = '\0';
            if (!g_tuner_active && !g_block_picker_open)
                AX_print_screen();
        }
    } else if (strncmp(msg, "ax_ms ", 6) == 0) {
        unsigned ms = (unsigned)atoi(msg + 6);
        apply_model_input_size((uint8_t)ms);
    } else if (strncmp(msg, "ax_tun ", 7) == 0) {
        char note[8] = {0};
        int cents = 0;
        unsigned ref = 440;
        if (sscanf(msg + 7, "%7s %d %u", note, &cents, &ref) >= 2) {
            strncpy(g_tuner_note, note, sizeof(g_tuner_note) - 1);
            g_tuner_note[sizeof(g_tuner_note) - 1] = '\0';
            if (cents < -50) cents = -50;
            if (cents > 50)  cents = 50;
            g_tuner_cents = (int8_t)cents;
            if (ref >= 400 && ref <= 480)
                g_tuner_ref_hz = (uint16_t)ref;
            if (g_tuner_active)
                AX_print_screen();
        }
    } else if (strncmp(msg, "ax_mtr ", 7) == 0) {
        unsigned in_p = 0, out_p = 0, clip = 0;
        if (sscanf(msg + 7, "%u %u %u", &in_p, &out_p, &clip) >= 2) {
            if (in_p > 100) in_p = 100;
            if (out_p > 100) out_p = 100;
            g_meter_in_pct = (uint8_t)in_p;
            g_meter_out_pct = (uint8_t)out_p;
            g_meter_clip = (clip != 0);
            if (!g_tuner_active && !g_block_picker_open)
                AX_print_screen();
        }
    }
}

bool AX_is_tuner_active(void)
{
    return g_tuner_active;
}
