#pragma once

#include <stdint.h>

/*
 * Data and primitives for the AULA F75 rendering engines.
 *
 * Stock firmware key ID encoding: `col * 8 + row`, `0xFF` for "no key".
 */

#define AULA_FX_COLS 15
#define AULA_FX_ROWS 6

/*
 * Stock color modes: 0 to 6 are fixed colors (CODE 0xC800), 7 is rainbow,
 * which reads the hue wheel (`aula_rgb_wheel`).
 */
#define AULA_FX_COLOR_MODES 8
#define AULA_FX_COLOR_WHEEL ((uint8_t)(AULA_FX_COLOR_MODES - 1))
/* Mode 8, beyond the stock ones: an arbitrary color, aula_fx_custom[] (set by
 * VialRGB from its hue / saturation picker). Not in the cycle of the Fn key. */
#define AULA_FX_COLOR_CUSTOM ((uint8_t)AULA_FX_COLOR_MODES)
extern __xdata uint8_t aula_fx_custom[3];
void                   aula_fx_color(uint8_t mode, uint8_t out[3]);

/*
 * Stock key map, CODE 0xC500, indexed as `col * 6 + row`: returns the ID
 * `col * 8 + row`, or AULA_FX_NO_KEY when the grid slot has no key. Serves
 * as both a presence test and a spatial map -- see the comment in aula_fx.c.
 */
#define AULA_FX_NO_KEY ((uint8_t)0xFF)
uint8_t aula_fx_key_id(uint8_t col, uint8_t row);

/*
 * Spatial column of an electrical column: `aula_fx_key_id() >> 3`. Identity
 * everywhere except on row 4, which permutes.
 */
uint8_t aula_fx_render_col(uint8_t col, uint8_t row);

/* Pseudo-random draw, 0-255. */
uint8_t aula_fx_rand(void);
