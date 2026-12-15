// MechPong mechanical 7-segment scoreboard.
//
// This Wokwi custom chip emulates the four Alfa-Zeta / Flipdigits magnetic
// 7-segment digit modules. All modules share the Pico Serial1 bus with the WAV
// Trigger (57600 baud). Each digit slot has its own configurable identification
// number (address) and only updates when an incoming Alfa-Zeta frame matches:
//
//     0x80 | 0x89 | <address> | <seven-segment mask> | 0x8F
//
// Address 0xFF is accepted as a broadcast. The chip renders four
// mechanical-looking segment digits: Player 2's score on the left (red accent)
// and Player 1's score on the right (blue accent), matching the playfield
// sides.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "wokwi-api.h"

#include "../../../lib/Utils/ScoreDisplayProtocol.h"

#define DISPLAY_WIDTH 336
#define DISPLAY_HEIGHT 132

#define DIGIT_COUNT SCORE_DISPLAY_DIGIT_COUNT
#define DIGIT_W 64
#define DIGIT_H 104
#define DIGIT_T 12
#define DIGIT_Y 10

#define SLOT_P2_TENS 0
#define SLOT_P2_ONES 1
#define SLOT_P1_TENS 2
#define SLOT_P1_ONES 3

#define ANIM_DURATION_NS 220000000ULL

static const int slot_x[DIGIT_COUNT] = {12, 86, 186, 260};

typedef enum
{
    RX_WAIT_HEADER,
    RX_WAIT_COMMAND,
    RX_WAIT_ADDRESS,
    RX_WAIT_DATA,
    RX_WAIT_END,
} rx_state_t;

typedef struct
{
    uint32_t id;
    uint8_t shown_mask;
    uint8_t from_mask;
    uint8_t target_mask;
    bool animating;
    uint64_t anim_start_ns;
    int x;
} digit_slot_t;

typedef struct
{
    buffer_t framebuffer;
    uint32_t width;
    uint32_t height;
    digit_slot_t slots[DIGIT_COUNT];
    uart_dev_t uart;
    timer_t timer;
    rx_state_t rx_state;
    uint8_t rx_command;
    uint8_t rx_address;
    uint8_t rx_data;
    bool dirty;
} chip_state_t;

static chip_state_t state;
static uint32_t row_buffer[DISPLAY_WIDTH];

static uint32_t rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    return (uint32_t)r |
           ((uint32_t)g << 8) |
           ((uint32_t)b << 16) |
           ((uint32_t)a << 24);
}

#define COLOR_BG rgba(10, 10, 10, 255)
#define COLOR_PANEL_EDGE rgba(82, 73, 55, 255)
#define COLOR_PANEL rgba(26, 24, 20, 255)
#define COLOR_ON_FACE rgba(238, 224, 180, 255)
#define COLOR_ON_EDGE rgba(146, 126, 80, 255)
#define COLOR_OFF_FACE rgba(48, 45, 38, 255)
#define COLOR_OFF_EDGE rgba(27, 26, 22, 255)
#define COLOR_P1_ACCENT rgba(80, 170, 255, 255)
#define COLOR_P2_ACCENT rgba(255, 110, 110, 255)

static void fill_rect(int x, int y, int w, int h, uint32_t color)
{
    if (w <= 0 || h <= 0)
    {
        return;
    }

    if (x < 0)
    {
        w += x;
        x = 0;
    }
    if (y < 0)
    {
        h += y;
        y = 0;
    }
    if (x + w > (int)state.width)
    {
        w = (int)state.width - x;
    }
    if (y + h > (int)state.height)
    {
        h = (int)state.height - y;
    }
    if (w <= 0 || h <= 0)
    {
        return;
    }

    for (int i = 0; i < w; i++)
    {
        row_buffer[i] = color;
    }

    for (int row = 0; row < h; row++)
    {
        uint32_t offset =
            ((uint32_t)(y + row) * state.width + (uint32_t)x) * 4;
        buffer_write(state.framebuffer, offset, row_buffer,
                     (uint32_t)w * 4);
    }
}

static void draw_segment_rect(int x, int y, int w, int h, bool on)
{
    if (w <= 0 || h <= 0)
    {
        return;
    }

    const uint32_t face = on ? COLOR_ON_FACE : COLOR_OFF_FACE;
    const uint32_t edge = on ? COLOR_ON_EDGE : COLOR_OFF_EDGE;

    fill_rect(x, y, w, h, edge);
    if (w > 4 && h > 4)
    {
        fill_rect(x + 2, y + 2, w - 4, h - 4, face);
    }
    else
    {
        fill_rect(x, y, w, h, face);
    }
}

static void draw_h_segment(int x, int y, int w, int thickness, bool on)
{
    int t = thickness;
    if (t < 3)
    {
        t = 3;
    }
    if (t > DIGIT_T)
    {
        t = DIGIT_T;
    }
    draw_segment_rect(x, y + (DIGIT_T - t) / 2, w, t, on);
}

static void draw_v_segment(int x, int y, int h, int thickness, bool on)
{
    int t = thickness;
    if (t < 3)
    {
        t = 3;
    }
    if (t > DIGIT_T)
    {
        t = DIGIT_T;
    }
    draw_segment_rect(x + (DIGIT_T - t) / 2, y, t, h, on);
}

static void draw_digit(const digit_slot_t *slot, uint64_t now)
{
    const int x = slot->x;
    const int y = DIGIT_Y;

    // Mechanical housing and dark recessed face.
    fill_rect(x - 4, y - 4, DIGIT_W + 8, DIGIT_H + 8, COLOR_PANEL_EDGE);
    fill_rect(x - 2, y - 2, DIGIT_W + 4, DIGIT_H + 4, COLOR_PANEL);

    int progress = 1000;
    int flip_thickness = DIGIT_T;
    bool animating = slot->animating;

    if (animating)
    {
        uint64_t elapsed = now - slot->anim_start_ns;
        if (elapsed > ANIM_DURATION_NS)
        {
            elapsed = ANIM_DURATION_NS;
        }

        progress = (int)((elapsed * 1000ULL) / ANIM_DURATION_NS);
        int scale = progress * 2 - 1000;
        if (scale < 0)
        {
            scale = -scale;
        }
        flip_thickness = (DIGIT_T * scale) / 1000;
        if (flip_thickness < 3)
        {
            flip_thickness = 3;
        }
    }

    const uint8_t mask_from = animating ? slot->from_mask : slot->shown_mask;
    const uint8_t mask_to = animating ? slot->target_mask : slot->shown_mask;

    const int hx = x + DIGIT_T;
    const int hw = DIGIT_W - 2 * DIGIT_T;
    const int middle_y = y + (DIGIT_H - DIGIT_T) / 2;
    const int bottom_y = y + DIGIT_H - DIGIT_T;
    const int upper_y = y + DIGIT_T + 2;
    const int upper_h = middle_y - 2 - upper_y;
    const int lower_y = middle_y + DIGIT_T + 2;
    const int lower_h = bottom_y - 2 - lower_y;
    const int left_x = x;
    const int right_x = x + DIGIT_W - DIGIT_T;

    for (uint8_t segment = 0; segment < 7; segment++)
    {
        const bool from_on = (mask_from & (1u << segment)) != 0;
        const bool to_on = (mask_to & (1u << segment)) != 0;
        bool on = from_on;
        int thickness = DIGIT_T;

        if (animating && from_on != to_on)
        {
            on = (progress < 500) ? from_on : to_on;
            thickness = flip_thickness;
        }
        else if (animating)
        {
            on = from_on;
        }
        else
        {
            on = from_on;
        }

        switch (segment)
        {
        case 0: // A top
            draw_h_segment(hx, y, hw, thickness, on);
            break;
        case 1: // B upper right
            draw_v_segment(right_x, upper_y, upper_h, thickness, on);
            break;
        case 2: // C lower right
            draw_v_segment(right_x, lower_y, lower_h, thickness, on);
            break;
        case 3: // D bottom
            draw_h_segment(hx, bottom_y, hw, thickness, on);
            break;
        case 4: // E lower left
            draw_v_segment(left_x, lower_y, lower_h, thickness, on);
            break;
        case 5: // F upper left
            draw_v_segment(left_x, upper_y, upper_h, thickness, on);
            break;
        case 6: // G middle
            draw_h_segment(hx, middle_y, hw, thickness, on);
            break;
        default:
            break;
        }
    }
}

static void draw_frame(uint64_t now)
{
    fill_rect(0, 0, (int)state.width, (int)state.height, COLOR_BG);

    // Accent bars match the playfield paddle colors: Player 2 left, Player 1
    // right.
    fill_rect(8, 122, 146, 4, COLOR_P2_ACCENT);
    fill_rect(182, 122, 146, 4, COLOR_P1_ACCENT);

    for (uint8_t i = 0; i < DIGIT_COUNT; i++)
    {
        draw_digit(&state.slots[i], now);
    }
}

static void set_slot_mask(digit_slot_t *slot, uint8_t new_mask)
{
    new_mask &= 0x7F;

    if (slot->animating)
    {
        if (slot->target_mask == new_mask)
        {
            return;
        }
        // Previous flip has not finished; settle it before starting the new
        // one so the face never gets stuck between digits.
        slot->shown_mask = slot->target_mask;
        slot->animating = false;
    }
    else if (slot->shown_mask == new_mask)
    {
        return;
    }

    slot->from_mask = slot->shown_mask;
    slot->target_mask = new_mask;

    if (slot->from_mask == slot->target_mask)
    {
        slot->shown_mask = slot->target_mask;
        return;
    }

    slot->anim_start_ns = get_sim_nanos();
    slot->animating = true;
    state.dirty = true;
}

static void apply_frame(void)
{
    if (state.rx_command != SCORE_DISPLAY_CMD_SHOW &&
        state.rx_command != SCORE_DISPLAY_CMD_SHOW_DELAYED)
    {
        return;
    }

    const uint8_t segment_mask = state.rx_data & 0x7F;
    const bool broadcast =
        state.rx_address == SCORE_DISPLAY_BROADCAST_ADDRESS;
    bool matched = false;

    for (uint8_t i = 0; i < DIGIT_COUNT; i++)
    {
        if (broadcast ||
            state.slots[i].id == (uint32_t)state.rx_address)
        {
            set_slot_mask(&state.slots[i], segment_mask);
            matched = true;
        }
    }

    if (matched)
    {
        printf("MechPong scoreboard: addr=0x%02X mask=0x%02X\n",
               (unsigned)state.rx_address, (unsigned)segment_mask);
        state.dirty = false;
        draw_frame(get_sim_nanos());
    }
}

static void reset_parser(void)
{
    state.rx_state = RX_WAIT_HEADER;
    state.rx_command = 0;
    state.rx_address = 0;
    state.rx_data = 0;
}

static void on_uart_rx_data(void *user_data, uint8_t byte)
{
    (void)user_data;

    switch (state.rx_state)
    {
    case RX_WAIT_HEADER:
        if (byte == SCORE_DISPLAY_HEADER)
        {
            state.rx_state = RX_WAIT_COMMAND;
        }
        break;

    case RX_WAIT_COMMAND:
        if (byte == SCORE_DISPLAY_CMD_SHOW ||
            byte == SCORE_DISPLAY_CMD_SHOW_DELAYED)
        {
            state.rx_command = byte;
            state.rx_state = RX_WAIT_ADDRESS;
        }
        else if (byte == SCORE_DISPLAY_HEADER)
        {
            // Restart on a fresh header.
            state.rx_state = RX_WAIT_COMMAND;
        }
        else
        {
            reset_parser();
        }
        break;

    case RX_WAIT_ADDRESS:
        // Any byte is a valid address (0x00..0xFE, or 0xFF broadcast),
        // including 0x80.
        state.rx_address = byte;
        state.rx_state = RX_WAIT_DATA;
        break;

    case RX_WAIT_DATA:
        state.rx_data = byte;
        state.rx_state = RX_WAIT_END;
        break;

    case RX_WAIT_END:
        if (byte == SCORE_DISPLAY_END)
        {
            apply_frame();
            reset_parser();
        }
        else if (byte == SCORE_DISPLAY_HEADER)
        {
            state.rx_state = RX_WAIT_COMMAND;
        }
        else
        {
            reset_parser();
        }
        break;
    }
}

static void on_timer(void *user_data)
{
    (void)user_data;

    const uint64_t now = get_sim_nanos();
    bool redraw = state.dirty;

    for (uint8_t i = 0; i < DIGIT_COUNT; i++)
    {
        digit_slot_t *slot = &state.slots[i];
        if (!slot->animating)
        {
            continue;
        }

        if (now - slot->anim_start_ns >= ANIM_DURATION_NS)
        {
            slot->shown_mask = slot->target_mask;
            slot->animating = false;
            redraw = true;
        }
        else
        {
            redraw = true;
        }
    }

    if (redraw)
    {
        state.dirty = false;
        draw_frame(now);
    }
}

void chip_init(void)
{
    state.width = DISPLAY_WIDTH;
    state.height = DISPLAY_HEIGHT;
    state.framebuffer = framebuffer_init(&state.width, &state.height);

    const uint32_t p1TensAttr =
        attr_init("p1TensId", SCORE_DISPLAY_DEFAULT_ID_P1_TENS);
    const uint32_t p1OnesAttr =
        attr_init("p1OnesId", SCORE_DISPLAY_DEFAULT_ID_P1_ONES);
    const uint32_t p2TensAttr =
        attr_init("p2TensId", SCORE_DISPLAY_DEFAULT_ID_P2_TENS);
    const uint32_t p2OnesAttr =
        attr_init("p2OnesId", SCORE_DISPLAY_DEFAULT_ID_P2_ONES);

    const uint32_t slotIds[DIGIT_COUNT] = {
        attr_read(p2TensAttr),
        attr_read(p2OnesAttr),
        attr_read(p1TensAttr),
        attr_read(p1OnesAttr),
    };

    for (uint8_t i = 0; i < DIGIT_COUNT; i++)
    {
        digit_slot_t *slot = &state.slots[i];
        slot->id = slotIds[i];
        slot->shown_mask = SCORE_DISPLAY_DIGIT_0;
        slot->from_mask = SCORE_DISPLAY_DIGIT_0;
        slot->target_mask = SCORE_DISPLAY_DIGIT_0;
        slot->animating = false;
        slot->anim_start_ns = 0;
        slot->x = slot_x[i];
    }

    reset_parser();

    // Draw the initial 00:00 before configuring UART/timers so the display is
    // visible even if a simulator API call fails.
    state.dirty = false;
    draw_frame(0);

    printf("MechPong mechanical scoreboard %ux%u ready "
           "(IDs P1=0x%02X,0x%02X P2=0x%02X,0x%02X)\n",
           state.width, state.height,
           (unsigned)state.slots[SLOT_P1_TENS].id,
           (unsigned)state.slots[SLOT_P1_ONES].id,
           (unsigned)state.slots[SLOT_P2_TENS].id,
           (unsigned)state.slots[SLOT_P2_ONES].id);

    // Use the documented UART setup (RX input, TX idle-high input pull-up).
    // The score displays are listen-only and never call uart_write().
    pin_t rx = pin_init("RX", INPUT);
    pin_t tx = pin_init("TX", INPUT_PULLUP);

    uart_config_t uart_config = {
        .user_data = &state,
        .rx = rx,
        .tx = tx,
        .baud_rate = 57600,
        .rx_data = on_uart_rx_data,
        .write_done = NULL,
    };
    state.uart = uart_init(&uart_config);

    timer_config_t timer_config = {
        .user_data = NULL,
        .callback = on_timer,
    };
    state.timer = timer_init(&timer_config);
    timer_start(state.timer, 16666, true); // ~60 fps while segments flip
}
