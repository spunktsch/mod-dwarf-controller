#include "mode_aidax.h"
#include "hardware.h"
#include "glcd.h"
#include "fonts.h"
#include "ledz.h"
#include "ui_comm.h"
#include <stdio.h>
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
    const char *label;
    float value;
    float min_val;
    float max_val;
    float step;
    float def_val;
    ax_fmt_t fmt;
    bool bipolar;
    const char * const *enum_labels;
    uint8_t enum_count;
} ax_param_t;

static const char * const k_gate_pos[]   = { "PRE", "POST", "DUAL" };
static const char * const k_eq_pos[]     = { "POST", "PRE" };
static const char * const k_mid_type[]   = { "PEAK", "BP" };
static const char * const k_amp_models[] = { "TW40", "JCM8", "5150", "DLX" };
static const char * const k_cab_irs[]    = { "V30-I5", "GB-57", "T75-R", "112-C" };
static const char * const k_dly_modes[]  = { "DIGI", "TAPE", "BBD", "PING", "DUAL" };
static const char * const k_rvb_modes[]  = { "ROOM", "HALL", "PLAT", "SPRG" };
static const char * const k_rvb_eras[]   = { "70S", "80S", "NOW" };

static const char * const k_rig_names[] = {
    "CALIFORNIA CLN",
    "BRIT CRUNCH 800",
    "HIGH GAIN 5150",
    "AMBIENT TWEED"
};
#define AX_RIG_COUNT (sizeof(k_rig_names) / sizeof(k_rig_names[0]))

static const char * const k_block_short[AX_BLOCK_COUNT] = {
    "GT", "AMP", "EQ", "CAB", "DLY", "RVB"
};

static const char * const k_block_full[AX_BLOCK_COUNT] = {
    "GATE", "AMP", "EQ", "CAB", "DELAY", "REVERB"
};

static const uint8_t k_block_led_color[AX_BLOCK_COUNT] = {
    CYAN,    /* GATE */
    GREEN,   /* AMP (Acid-Lime) */
    YELLOW,  /* EQ */
    WHITE,   /* CAB */
    BLUE,    /* DELAY */
    MAGENTA  /* REVERB */
};

/* 6 blocks x 3 subpages x 3 encoders */
static ax_param_t g_params[AX_BLOCK_COUNT][3][3];
static bool g_block_enabled[AX_BLOCK_COUNT];
static bool g_global_bypass;
static ax_block_t g_active_block;
static uint8_t g_active_subpage;
static uint8_t g_rig_index;
static bool g_block_picker_open;
static bool g_tuner_active;
static bool g_tuner_mute;
static int8_t g_tuner_cents;
static const char *g_tuner_note;

static void set_param(ax_block_t blk, uint8_t sub, uint8_t enc,
                      const char *label, float val, float mn, float mx, float step,
                      ax_fmt_t fmt, bool bipolar,
                      const char * const *enums, uint8_t enum_count)
{
    ax_param_t *p = &g_params[blk][sub][enc];
    p->label = label;
    p->value = val;
    p->min_val = mn;
    p->max_val = mx;
    p->step = step;
    p->def_val = val;
    p->fmt = fmt;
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
    g_active_subpage    = 0;
    g_rig_index         = 0;
    g_block_picker_open = false;
    g_tuner_active      = false;
    g_tuner_mute        = true;
    g_tuner_cents       = 0;
    g_tuner_note        = "A2";

    /* AMP block (default on boot) */
    set_param(AX_BLOCK_AMP, 0, 0, "INPUT",  0.0f, -12.0f, 12.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_AMP, 0, 1, "GAIN",  62.0f,   0.0f,100.0f, 2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_AMP, 0, 2, "OUTPUT", 0.0f, -15.0f, 15.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);

    set_param(AX_BLOCK_AMP, 1, 0, "BASS",   1.5f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_AMP, 1, 1, "MID",   -0.5f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_AMP, 1, 2, "TREBLE", 2.0f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);

    set_param(AX_BLOCK_AMP, 2, 0, "DEPTH",  0.5f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_AMP, 2, 1, "PRES",   1.0f,  -8.0f,  8.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);
    set_param(AX_BLOCK_AMP, 2, 2, "MODEL",  0.0f,   0.0f,  3.0f, 1.0f, AX_FMT_ENUM, false, k_amp_models, 4);

    /* GATE block */
    set_param(AX_BLOCK_GATE, 0, 0, "THRESH",-48.0f,-80.0f,  0.0f, 1.0f, AX_FMT_DB,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 0, 1, "RANGE", -60.0f,-90.0f,  0.0f, 2.0f, AX_FMT_DB,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 0, 2, "POS",     0.0f,  0.0f,  2.0f, 1.0f, AX_FMT_ENUM, false, k_gate_pos, 3);

    set_param(AX_BLOCK_GATE, 1, 0, "ATTACK",  2.0f,  0.0f, 50.0f, 1.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 1, 1, "HOLD",   25.0f,  0.0f,200.0f, 5.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 1, 2, "RELEAS", 80.0f, 10.0f,500.0f,10.0f, AX_FMT_MS,   false, NULL, 0);

    set_param(AX_BLOCK_GATE, 2, 0, "HYST",    4.0f,  0.0f, 12.0f, 0.5f, AX_FMT_DB,   false, NULL, 0);
    set_param(AX_BLOCK_GATE, 2, 1, "LOOKAH",  1.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);
    set_param(AX_BLOCK_GATE, 2, 2, "ACTIVE",  1.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);

    /* EQ Fine-Tune block */
    set_param(AX_BLOCK_EQ, 0, 0, "BFREQ",  305.0f,  75.0f, 600.0f, 15.0f, AX_FMT_HZ,   false, NULL, 0);
    set_param(AX_BLOCK_EQ, 0, 1, "MFREQ",  750.0f, 150.0f,5000.0f, 50.0f, AX_FMT_HZ,   false, NULL, 0);
    set_param(AX_BLOCK_EQ, 0, 2, "TFREQ", 2000.0f,1000.0f,4000.0f,100.0f, AX_FMT_HZ,   false, NULL, 0);

    set_param(AX_BLOCK_EQ, 1, 0, "MID Q",    0.7f,   0.2f,   5.0f,  0.1f, AX_FMT_Q,    false, NULL, 0);
    set_param(AX_BLOCK_EQ, 1, 1, "MTYPE",    0.0f,   0.0f,   1.0f,  1.0f, AX_FMT_ENUM, false, k_mid_type, 2);
    set_param(AX_BLOCK_EQ, 1, 2, "EQ POS",   0.0f,   0.0f,   1.0f,  1.0f, AX_FMT_ENUM, false, k_eq_pos, 2);

    set_param(AX_BLOCK_EQ, 2, 0, "A-ALIAS", 66.0f,   0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_EQ, 2, 1, "DC BLK",   1.0f,   0.0f,   1.0f,  1.0f, AX_FMT_BOOL, false, NULL, 0);
    set_param(AX_BLOCK_EQ, 2, 2, "PARAM2",   0.0f,   0.0f,   1.0f,  0.0f, AX_FMT_LOCKED, false, NULL, 0);

    /* CAB block */
    set_param(AX_BLOCK_CAB, 0, 0, "CAB IR",  0.0f,  0.0f,  3.0f, 1.0f, AX_FMT_ENUM, false, k_cab_irs, 4);
    set_param(AX_BLOCK_CAB, 0, 1, "CAB ON",  1.0f,  0.0f,  1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);
    set_param(AX_BLOCK_CAB, 0, 2, "EQ POS",  0.0f,  0.0f,  1.0f, 1.0f, AX_FMT_ENUM, false, k_eq_pos, 2);

    set_param(AX_BLOCK_CAB, 1, 0, "LOCUT",  80.0f, 20.0f,300.0f,10.0f, AX_FMT_HZ,   false, NULL, 0);
    set_param(AX_BLOCK_CAB, 1, 1, "HICUT",7500.0f,2000.0f,12000.0f,250.0f,AX_FMT_HZ,false, NULL, 0);
    set_param(AX_BLOCK_CAB, 1, 2, "LEVEL",   0.0f,-12.0f, 12.0f, 0.5f, AX_FMT_DB,   true,  NULL, 0);

    set_param(AX_BLOCK_CAB, 2, 0, "CAB IR",  0.0f,  0.0f,  3.0f, 1.0f, AX_FMT_ENUM, false, k_cab_irs, 4);
    set_param(AX_BLOCK_CAB, 2, 1, "PARAM1",  0.0f,  0.0f,  1.0f, 0.0f, AX_FMT_LOCKED, false, NULL, 0);
    set_param(AX_BLOCK_CAB, 2, 2, "PARAM2",  0.0f,  0.0f,  1.0f, 0.0f, AX_FMT_LOCKED, false, NULL, 0);

    /* DELAY block */
    set_param(AX_BLOCK_DELAY, 0, 0, "MIX",   28.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 0, 1, "TIME", 420.0f, 20.0f,1200.0f, 10.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 0, 2, "FDBK",  38.0f,  0.0f, 110.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);

    set_param(AX_BLOCK_DELAY, 1, 0, "MODE",   1.0f,  0.0f,   4.0f,  1.0f, AX_FMT_ENUM, false, k_dly_modes, 5);
    set_param(AX_BLOCK_DELAY, 1, 1, "MOD",   18.0f,  0.0f, 100.0f,  2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 1, 2, "TRAILS", 1.0f,  0.0f,   1.0f,  1.0f, AX_FMT_BOOL, false, NULL, 0);

    set_param(AX_BLOCK_DELAY, 2, 0, "LOCUT",180.0f, 20.0f,1000.0f, 20.0f, AX_FMT_HZ,   false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 2, 1, "HICUT",4200.0f,1000.0f,12000.0f,200.0f,AX_FMT_HZ,false, NULL, 0);
    set_param(AX_BLOCK_DELAY, 2, 2, "WIDTH", 80.0f,  0.0f, 100.0f,  5.0f, AX_FMT_PCT,  false, NULL, 0);

    /* REVERB block */
    set_param(AX_BLOCK_REVERB, 0, 0, "MIX",   24.0f,  0.0f, 100.0f, 2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 0, 1, "DECAY", 45.0f,  0.0f, 100.0f, 2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 0, 2, "MODE",   1.0f,  0.0f,   3.0f, 1.0f, AX_FMT_ENUM, false, k_rvb_modes, 4);

    set_param(AX_BLOCK_REVERB, 1, 0, "SIZE",  60.0f,  0.0f, 100.0f, 2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 1, 1, "ERA",    2.0f,  0.0f,   2.0f, 1.0f, AX_FMT_ENUM, false, k_rvb_eras, 3);
    set_param(AX_BLOCK_REVERB, 1, 2, "FREEZE", 0.0f,  0.0f,   1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);

    set_param(AX_BLOCK_REVERB, 2, 0, "PREDLY",20.0f,  0.0f, 200.0f, 5.0f, AX_FMT_MS,   false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 2, 1, "DAMP",  40.0f,  0.0f, 100.0f, 2.0f, AX_FMT_PCT,  false, NULL, 0);
    set_param(AX_BLOCK_REVERB, 2, 2, "TRAILS", 1.0f,  0.0f,   1.0f, 1.0f, AX_FMT_BOOL, false, NULL, 0);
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
        /* Dotted/minimal frame for unavailable conditioned parameter */
        for (uint8_t px = x; px < x + w; px += 3) {
            glcd_set_pixel(disp, px, y, GLCD_BLACK);
            glcd_set_pixel(disp, px, (uint8_t)(y + h - 1), GLCD_BLACK);
        }
        draw_text_centered(disp, x, w, (uint8_t)(y + 4), p->label, Terminal3x5, GLCD_BLACK);
        draw_text_centered(disp, x, w, (uint8_t)(y + 18), "---", Terminal5x7, GLCD_BLACK);
        return;
    }

    /* Crisp 1px column frame */
    glcd_rect(disp, x, y, w, h, GLCD_BLACK);

    /* Parameter label at top */
    draw_text_centered(disp, (uint8_t)(x + 1), (uint8_t)(w - 2), (uint8_t)(y + 3), p->label, Terminal3x5, GLCD_BLACK);

    /* Proportional bar gauge in middle (x+4 .. x+35, w=32, h=7) */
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

    /* Numeric readout at bottom */
    char val_buf[12];
    format_param_value(p, val_buf, sizeof(val_buf));
    draw_text_centered(disp, (uint8_t)(x + 1), (uint8_t)(w - 2), (uint8_t)(y + 23), val_buf, Terminal5x7, GLCD_BLACK);
}

static void draw_signal_chain_strip(glcd_t *disp)
{
    /* 6 blocks across 128 px: 21 px each (x = 1 + i*21) */
    for (uint8_t i = 0; i < AX_BLOCK_COUNT; i++) {
        uint8_t x = (uint8_t)(1 + i * 21);
        uint8_t w = 20;
        bool focused = (i == (uint8_t)g_active_block);
        bool enabled = g_block_enabled[i];

        draw_text_centered(disp, x, w, 48, k_block_short[i], Terminal3x5, GLCD_BLACK);
        if (focused) {
            glcd_rect_invert(disp, x, 47, w, 7);
        } else if (enabled) {
            glcd_hline(disp, (uint8_t)(x + 3), 54, (uint8_t)(w - 6), GLCD_BLACK);
        }
    }
}

static void draw_footswitch_footer(glcd_t *disp)
{
    /* 3 footswitch slots across 128 px at y=56..63 */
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

    /* Top bar (draw black then invert) */
    glcd_text(disp, 3, 1, "AIDA-X TUNER", Terminal5x7, GLCD_BLACK);
    glcd_text(disp, 96, 1, g_tuner_mute ? "MUTE" : "LIVE", Terminal5x7, GLCD_BLACK);
    glcd_rect_invert(disp, 0, 0, 128, 10);

    /* Note display box */
    glcd_rect(disp, 44, 14, 40, 18, GLCD_BLACK);
    draw_text_centered(disp, 44, 40, 19, g_tuner_note, Terminal7x8, GLCD_BLACK);

    /* Cents & A4 reference readouts */
    char cents_buf[12];
    if (g_tuner_cents > 0)
        snprintf(cents_buf, sizeof(cents_buf), "+%dc", g_tuner_cents);
    else
        snprintf(cents_buf, sizeof(cents_buf), "%dc", g_tuner_cents);
    glcd_text(disp, 4, 20, cents_buf, Terminal5x7, GLCD_BLACK);
    glcd_text(disp, 92, 20, "440Hz", Terminal5x7, GLCD_BLACK);

    /* Horizontal cent deviation bar (-50..+50) */
    const uint8_t bx = 8;
    const uint8_t by = 38;
    const uint8_t bw = 112;
    const uint8_t mid = (uint8_t)(bx + bw / 2);
    glcd_hline(disp, bx, (uint8_t)(by + 4), bw, GLCD_BLACK);
    glcd_vline(disp, bx, by, 9, GLCD_BLACK);
    glcd_vline(disp, (uint8_t)(bx + bw - 1), by, 9, GLCD_BLACK);

    /* Center lock diamond */
    glcd_vline(disp, mid, (uint8_t)(by - 2), 13, GLCD_BLACK);
    glcd_rect_fill(disp, (uint8_t)(mid - 2), (uint8_t)(by + 2), 5, 5, GLCD_BLACK);

    /* Needle cursor */
    int32_t offset = ((int32_t)g_tuner_cents * (int32_t)(bw / 2 - 4)) / 50;
    uint8_t nx = (uint8_t)((int32_t)mid + offset);
    glcd_rect_fill(disp, (uint8_t)(nx - 2), (uint8_t)(by - 1), 5, 11, GLCD_BLACK);

    /* In-tune status + exit hint */
    bool locked = (g_tuner_cents >= -2 && g_tuner_cents <= 2);
    if (locked) {
        draw_text_centered(disp, 34, 60, 55, "IN TUNE", Terminal3x5, GLCD_BLACK);
        glcd_rect_invert(disp, 34, 53, 60, 9);
    } else {
        draw_text_centered(disp, 0, 128, 55, "A+B EXIT  K1:MUTE", Terminal3x5, GLCD_BLACK);
    }

    glcd_update(disp);
}

static void draw_block_picker_screen(glcd_t *disp)
{
    glcd_clear(disp, GLCD_WHITE);

    glcd_text(disp, 3, 1, "SIGNAL CHAIN", Terminal5x7, GLCD_BLACK);
    glcd_text(disp, 100, 2, "SHIFT", Terminal3x5, GLCD_BLACK);
    glcd_rect_invert(disp, 0, 0, 128, 10);

    /* 2 rows x 3 columns of block cards */
    for (uint8_t i = 0; i < AX_BLOCK_COUNT; i++) {
        uint8_t col = (uint8_t)(i % 3);
        uint8_t row = (uint8_t)(i / 3);
        uint8_t x = (uint8_t)(2 + col * 42);
        uint8_t y = (uint8_t)(13 + row * 21);
        uint8_t w = 40;
        uint8_t h = 18;
        bool focused = (i == (uint8_t)g_active_block);

        draw_text_centered(disp, x, w, (uint8_t)(y + 2), k_block_full[i], Terminal5x7, GLCD_BLACK);
        draw_text_centered(disp, x, w, (uint8_t)(y + 11), g_block_enabled[i] ? "ON" : "BYP", Terminal3x5, GLCD_BLACK);
        if (focused) {
            glcd_rect_invert(disp, x, y, w, h);
        } else {
            glcd_rect(disp, x, y, w, h, GLCD_BLACK);
        }
    }

    draw_text_centered(disp, 0, 128, 57, "K1:SELECT  K2:BYP  SHFT:OK", Terminal3x5, GLCD_BLACK);
    glcd_update(disp);
}

void AX_update_leds(void)
{
    if (g_tuner_active) {
        bool locked = (g_tuner_cents >= -2 && g_tuner_cents <= 2);
        uint8_t col = locked ? GREEN : YELLOW;
        ledz_on(hardware_leds(AX_LED_MOD), col);
        ledz_on(hardware_leds(AX_LED_FOOT_A), g_tuner_mute ? RED : GREEN);
        ledz_off(hardware_leds(AX_LED_FOOT_B), WHITE);
        ledz_off(hardware_leds(AX_LED_FOOT_C), WHITE);
        ledz_off(hardware_leds(AX_LED_KNOB_1), WHITE);
        ledz_off(hardware_leds(AX_LED_KNOB_2), WHITE);
        ledz_off(hardware_leds(AX_LED_KNOB_3), WHITE);
        return;
    }

    /* MOD Pilot LED: Acid-Lime when processing, Red when globally bypassed */
    ledz_on(hardware_leds(AX_LED_MOD), g_global_bypass ? RED : GREEN);

    /* Knob 1..3 LEDs: Semantic color of active block, off if parameter locked */
    uint8_t blk_col = k_block_led_color[g_active_block];
    for (uint8_t i = 0; i < 3; i++) {
        ledz_t *led = hardware_leds((uint8_t)(AX_LED_KNOB_1 + i));
        if (g_params[g_active_block][g_active_subpage][i].fmt == AX_FMT_LOCKED || !g_block_enabled[g_active_block])
            ledz_off(led, WHITE);
        else
            ledz_on(led, blk_col);
    }

    /* Footswitch A/B/C LEDs */
    if (!g_global_bypass)
        ledz_on(hardware_leds(AX_LED_FOOT_A), GREEN);
    else
        ledz_off(hardware_leds(AX_LED_FOOT_A), WHITE);

    if (g_block_enabled[AX_BLOCK_DELAY])
        ledz_on(hardware_leds(AX_LED_FOOT_B), BLUE);
    else
        ledz_off(hardware_leds(AX_LED_FOOT_B), WHITE);

    if (g_block_enabled[AX_BLOCK_REVERB])
        ledz_on(hardware_leds(AX_LED_FOOT_C), MAGENTA);
    else
        ledz_off(hardware_leds(AX_LED_FOOT_C), WHITE);
}

void AX_print_screen(void)
{
    glcd_t *disp = hardware_glcds(0);

    if (g_tuner_active) {
        draw_tuner_screen(disp);
        AX_update_leds();
        return;
    }

    if (g_block_picker_open) {
        draw_block_picker_screen(disp);
        AX_update_leds();
        return;
    }

    glcd_clear(disp, GLCD_WHITE);

    /* Top bar (y=0..9): Inverted rig title + subpage indicator */
    char hdr[20];
    snprintf(hdr, sizeof(hdr), "%02u %.13s", (unsigned)(g_rig_index + 1), k_rig_names[g_rig_index]);
    glcd_text(disp, 2, 1, hdr, Terminal5x7, GLCD_BLACK);

    /* Subpage pips (I / II / III) on right of top bar */
    for (uint8_t s = 0; s < 3; s++) {
        uint8_t px = (uint8_t)(108 + s * 6);
        if (s == g_active_subpage)
            glcd_rect_fill(disp, px, 2, 4, 6, GLCD_BLACK);
        else
            glcd_rect(disp, px, 2, 4, 6, GLCD_BLACK);
    }
    glcd_rect_invert(disp, 0, 0, 128, 10);

    /* 3 Encoder columns */
    for (uint8_t c = 0; c < 3; c++) {
        draw_encoder_cell(disp, c, &g_params[g_active_block][g_active_subpage][c]);
    }

    /* 6-block signal-chain strip */
    draw_signal_chain_strip(disp);

    /* Footswitch footer */
    draw_footswitch_footer(disp);

    glcd_update(disp);
    AX_update_leds();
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

    if (g_block_picker_open) {
        if (encoder == 0) {
            int8_t next = (int8_t)g_active_block + dir;
            if (next < 0) next = AX_BLOCK_COUNT - 1;
            if (next >= AX_BLOCK_COUNT) next = 0;
            g_active_block = (ax_block_t)next;
            g_active_subpage = 0;
            AX_print_screen();
        }
        return;
    }

    ax_param_t *p = &g_params[g_active_block][g_active_subpage][encoder];
    if (p->fmt == AX_FMT_LOCKED)
        return;

    float v = p->value + (float)dir * p->step;
    if (v < p->min_val) v = p->min_val;
    if (v > p->max_val) v = p->max_val;
    p->value = v;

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

void AX_enc_enter(uint8_t encoder)
{
    if (encoder >= 3)
        return;

    if (g_tuner_active) {
        if (encoder == 0) {
            g_tuner_mute = !g_tuner_mute;
            AX_print_screen();
        }
        return;
    }

    if (g_block_picker_open) {
        if (encoder == 1) {
            g_block_enabled[g_active_block] = !g_block_enabled[g_active_block];
        } else {
            g_block_picker_open = false;
        }
        AX_print_screen();
        return;
    }

    ax_param_t *p = &g_params[g_active_block][g_active_subpage][encoder];
    if (p->fmt == AX_FMT_BOOL) {
        p->value = (p->value >= 0.5f) ? 0.0f : 1.0f;
    } else if (p->fmt == AX_FMT_ENUM && p->enum_count > 0) {
        int next = ((int)(p->value + 0.5f) + 1) % (int)p->enum_count;
        p->value = (float)next;
    } else if (p->fmt != AX_FMT_LOCKED) {
        /* Reset to canonical default on push */
        p->value = p->def_val;
    }
    AX_print_screen();
}

void AX_button_pressed(uint8_t button)
{
    if (g_tuner_active) {
        g_tuner_active = false;
        AX_print_screen();
        return;
    }

    if (g_block_picker_open) {
        g_block_picker_open = false;
    }

    if (button < 3) {
        g_active_subpage = button;
        AX_print_screen();
    }
}

void AX_foot_change(uint8_t foot, uint8_t pressed)
{
    if (!pressed)
        return;

    if (g_tuner_active) {
        g_tuner_active = false;
        AX_print_screen();
        return;
    }

    /* Dwarf mapping: foot 2 = Footswitch A, foot 0 = Footswitch B, foot 1 = Footswitch C */
    if (foot == 2) {
        g_global_bypass = !g_global_bypass;
    } else if (foot == 0) {
        g_block_enabled[AX_BLOCK_DELAY] = !g_block_enabled[AX_BLOCK_DELAY];
    } else if (foot == 1) {
        g_block_enabled[AX_BLOCK_REVERB] = !g_block_enabled[AX_BLOCK_REVERB];
    }
    AX_print_screen();
}

void AX_shift_pressed(void)
{
    if (g_tuner_active) {
        g_tuner_active = false;
        AX_print_screen();
        return;
    }
    g_block_picker_open = !g_block_picker_open;
    AX_print_screen();
}

void AX_toggle_tuner(void)
{
    g_tuner_active = !g_tuner_active;
    g_block_picker_open = false;
    AX_print_screen();
}

void AX_next_rig(int8_t delta)
{
    int8_t idx = (int8_t)g_rig_index + delta;
    if (idx < 0) idx = (int8_t)(AX_RIG_COUNT - 1);
    if (idx >= (int8_t)AX_RIG_COUNT) idx = 0;
    g_rig_index = (uint8_t)idx;
    AX_print_screen();
}

bool AX_is_tuner_active(void)
{
    return g_tuner_active;
}
