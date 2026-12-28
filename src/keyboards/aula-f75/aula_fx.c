#include "aula_fx.h"

/*
 * The seven fixed colors, CODE 0xC800.
 *
 * Mode 7 does not read this table -- it is rainbow mode, which pulls from the
 * wheel in `aula_rgb_wheel()`.
 */
static const __code uint8_t colors[AULA_FX_COLOR_MODES - 1][3] = {
    {255, 0, 0},     /* red     */
    {0, 255, 0},     /* green   */
    {0, 0, 255},     /* blue    */
    {255, 255, 0},   /* yellow  */
    {255, 0, 255},   /* magenta */
    {0, 255, 255},   /* cyan    */
    {255, 255, 255}, /* white   */
};

__xdata uint8_t aula_fx_custom[3]; /* set at boot by VialRGB (vialrgb_apply) */

void aula_fx_color(uint8_t mode, uint8_t out[3])
{
    if (mode == AULA_FX_COLOR_CUSTOM) {
        out[0] = aula_fx_custom[0];
        out[1] = aula_fx_custom[1];
        out[2] = aula_fx_custom[2];
        return;
    }
    const uint8_t i = (mode < (uint8_t)(AULA_FX_COLOR_MODES - 1)) ? mode : 0;

    out[0] = colors[i][0];
    out[1] = colors[i][1];
    out[2] = colors[i][2];
}

/*
 * THE STOCK KEY MAP -- CODE 0xC500, copied verbatim (first 15 columns).
 *
 * Indexed as `col * 6 + row`, it returns the stock key ID, `col * 8 + row`,
 * or `0xFF` when the grid slot has no key:
 *   - `id == 0xFF` <=> no key (six positions out of ninety).
 *   - `id >> 3`    == the SPATIAL column (row 4 permutes col 12 -> col 1).
 *   - `id & 7`     == the row itself.
 */
static const __code uint8_t key_id[AULA_FX_COLS][AULA_FX_ROWS] = {
    {0x00, 0x01, 0x02, 0x03, 0x04, 0x05}, /* col  0 */
    {0xff, 0x09, 0x0a, 0x0b, 0x14, 0x0d}, /* col  1 */
    {0x10, 0x11, 0x12, 0x13, 0x1c, 0x15}, /* col  2 */
    {0x18, 0x19, 0x1a, 0x1b, 0x24, 0xff}, /* col  3 */
    {0x20, 0x21, 0x22, 0x23, 0x2c, 0xff}, /* col  4 */
    {0x28, 0x29, 0x2a, 0x2b, 0x34, 0x2d}, /* col  5 */
    {0x30, 0x31, 0x32, 0x33, 0x3c, 0xff}, /* col  6 */
    {0x38, 0x39, 0x3a, 0x3b, 0x44, 0xff}, /* col  7 */
    {0x40, 0x41, 0x42, 0x43, 0x4c, 0x45}, /* col  8 */
    {0x48, 0x49, 0x4a, 0x4b, 0x54, 0x4d}, /* col  9 */
    {0x50, 0x51, 0x52, 0x53, 0x5c, 0x55}, /* col 10 */
    {0x58, 0x59, 0x5a, 0x5b, 0x64, 0xff}, /* col 11 */
    {0x60, 0x61, 0x62, 0x63, 0x0c, 0x65}, /* col 12 */
    {0x68, 0x69, 0x6a, 0x6b, 0x6c, 0x6d}, /* col 13 */
    {0x70, 0x71, 0x72, 0x73, 0x74, 0x75}, /* col 14 */
};

uint8_t aula_fx_key_id(uint8_t col, uint8_t row)
{
    if (col >= AULA_FX_COLS || row >= AULA_FX_ROWS) {
        return AULA_FX_NO_KEY;
    }
    return key_id[col][row];
}

uint8_t aula_fx_render_col(uint8_t col, uint8_t row)
{
    const uint8_t id = aula_fx_key_id(col, row);

    return (id == AULA_FX_NO_KEY) ? col : (uint8_t)(id >> 3);
}

/* 8-bit xorshift PRNG for rain / twinkle seeding. */
static uint8_t rand_state = 0xa5;

uint8_t aula_fx_rand(void)
{
    rand_state ^= (uint8_t)(rand_state << 1);
    rand_state ^= (uint8_t)(rand_state >> 1);
    rand_state ^= (uint8_t)(rand_state << 2);
    return rand_state;
}
