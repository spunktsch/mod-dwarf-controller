#ifndef MODE_AIDAX_H
#define MODE_AIDAX_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    AX_BLOCK_GATE = 0,
    AX_BLOCK_AMP,
    AX_BLOCK_EQ,
    AX_BLOCK_CAB,
    AX_BLOCK_DELAY,
    AX_BLOCK_REVERB,
    AX_BLOCK_COUNT
} ax_block_t;

void AX_init(void);
void AX_draw_boot_splash(void);
void AX_set_state(void);
void AX_print_screen(void);
void AX_update_leds(void);

void AX_enc_up(uint8_t encoder);
void AX_enc_down(uint8_t encoder);
void AX_enc_enter(uint8_t encoder);
void AX_button_pressed(uint8_t button);
void AX_foot_change(uint8_t foot, uint8_t pressed);
void AX_shift_pressed(void);
void AX_close_overlays(void);
void AX_toggle_tuner(void);
void AX_toggle_rig_nav(void);
void AX_next_rig(int8_t delta);
void AX_handle_message(const char *msg);

bool AX_is_tuner_active(void);

#endif
