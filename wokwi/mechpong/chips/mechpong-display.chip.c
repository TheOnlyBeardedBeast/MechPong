// MechPong playfield visualizer.
//
// A Wokwi custom chip with a framebuffer display. It watches the four
// STEP/DIR pairs of the machine and integrates the step pulses into axis
// positions. The limit switch inputs re-home the matching axis so the display
// stays aligned after calibration.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "wokwi-api.h"

// Must match lib/Utils/Configuration.hpp (MICRO_STEP = 2).
#define GAMEPLAY_AREA_X 2760
#define GAMEPLAY_AREA_Y 2200
#define PADDLE_LIMIT 2040
#define PADDLE_CENTER 1020
#define PADDLE_WIDTH 320
#define BALL_WIDTH 80
#define BALL_WIDTH_HALF 40

// Firmware positions after homing (see Ball::calibrate/Paddle::calibrate).
#define BALL_X_HOME_POS (-BALL_WIDTH_HALF)
#define BALL_Y_HOME_POS (-(BALL_WIDTH_HALF >> 1))
#define PADDLE_HOME_POS (-(BALL_WIDTH + (BALL_WIDTH_HALF >> 2)))

#define DISPLAY_WIDTH 320

// Court and playfield layout in display pixels.
#define COURT_LEFT 8
#define COURT_TOP 8
#define COURT_RIGHT (DISPLAY_WIDTH - 8)
#define COURT_BOTTOM 192
#define COURT_THICKNESS 2

#define PLAY_LEFT 24
#define PLAY_RIGHT (DISPLAY_WIDTH - 24)
#define PLAY_TOP 24
#define PLAY_BOTTOM 176
#define PLAY_CENTER_Y ((PLAY_TOP + PLAY_BOTTOM) / 2)

#define AXIS_BALL_X 0
#define AXIS_BALL_Y 1
#define AXIS_PADDLE1 2
#define AXIS_PADDLE2 3
#define AXIS_COUNT 4

typedef struct
{
    pin_t step;
    pin_t dir;
    pin_t home;
    int32_t position;
    int32_t home_position;
    const char *name;
} axis_t;

typedef struct
{
    buffer_t framebuffer;
    uint32_t width;
    uint32_t height;
    axis_t axes[AXIS_COUNT];
    timer_t timer;
} chip_state_t;

static chip_state_t state;
static uint32_t row_buffer[DISPLAY_WIDTH];
static int last_ball_x = -1;
static int last_ball_y = -1;
static int last_paddle1_y = -1;
static int last_paddle2_y = -1;
static bool frame_drawn = false;

// Wokwi framebuffers store pixels as RGBA bytes. On little-endian WASM a
// uint32_t written as r | g << 8 | b << 16 | a << 24 has that byte order.
static uint32_t rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    return (uint32_t)r |
           ((uint32_t)g << 8) |
           ((uint32_t)b << 16) |
           ((uint32_t)a << 24);
}

#define COLOR_BG rgba(8, 20, 14, 255)
#define COLOR_BORDER rgba(60, 120, 90, 255)
#define COLOR_BALL rgba(245, 245, 225, 255)
#define COLOR_PADDLE1 rgba(80, 170, 255, 255)
#define COLOR_PADDLE2 rgba(255, 110, 110, 255)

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
        uint32_t offset = ((uint32_t)(y + row) * state.width + (uint32_t)x) * 4;
        buffer_write(state.framebuffer, offset, row_buffer, (uint32_t)w * 4);
    }
}

static int map_ball_x(int32_t position)
{
    if (position < 0)
    {
        position = 0;
    }
    if (position > GAMEPLAY_AREA_X)
    {
        position = GAMEPLAY_AREA_X;
    }

    return PLAY_LEFT +
           (int)(((int64_t)position * (PLAY_RIGHT - PLAY_LEFT)) / GAMEPLAY_AREA_X);
}

// Ball Y and paddle positions share a centered coordinate: the game compares
// ballY - GAMEPLAY_AREA_Y/2 with paddlePos - PADDLE_CENTER.
static int map_centered_y(int32_t centered)
{
    const int32_t half = GAMEPLAY_AREA_Y / 2;

    if (centered < -half)
    {
        centered = -half;
    }
    if (centered > half)
    {
        centered = half;
    }

    int offset = (int)(((int64_t)centered * (PLAY_BOTTOM - PLAY_TOP)) /
                       (2 * half));

    return PLAY_CENTER_Y - offset;
}

static int paddle_height_px(void)
{
    return (PADDLE_WIDTH * (PLAY_BOTTOM - PLAY_TOP)) / (GAMEPLAY_AREA_Y);
}

static void on_step(void *user_data, pin_t pin, uint32_t value)
{
    (void)pin;
    (void)value;

    axis_t *axis = (axis_t *)user_data;

    if (pin_read(axis->dir) == HIGH)
    {
        axis->position++;
    }
    else
    {
        axis->position--;
    }
}

static void on_home(void *user_data, pin_t pin, uint32_t value)
{
    (void)pin;

    axis_t *axis = (axis_t *)user_data;

    if (value == LOW)
    {
        axis->position = axis->home_position;
    }
}

static void draw_static(void)
{
    fill_rect(0, 0, (int)state.width, (int)state.height, COLOR_BG);

    fill_rect(COURT_LEFT, COURT_TOP,
              COURT_RIGHT - COURT_LEFT, COURT_THICKNESS, COLOR_BORDER);
    fill_rect(COURT_LEFT, COURT_BOTTOM - COURT_THICKNESS,
              COURT_RIGHT - COURT_LEFT, COURT_THICKNESS, COLOR_BORDER);
    fill_rect(COURT_LEFT, COURT_TOP,
              COURT_THICKNESS, COURT_BOTTOM - COURT_TOP, COLOR_BORDER);
    fill_rect(COURT_RIGHT - COURT_THICKNESS, COURT_TOP,
              COURT_THICKNESS, COURT_BOTTOM - COURT_TOP, COLOR_BORDER);
}

static void draw_frame(void)
{
    const int ball_half = 4;
    const int paddle_width = 6;
    const int paddle_height = paddle_height_px();
    const int paddle_half = (paddle_height + 1) / 2;
    // MatchInitState serves Player1 from the high-X side and Player2 from the
    // low-X side, so paddle 1 is drawn on the right and paddle 2 on the left.
    // The paddles sit on the playfield edges: a goal parks the ball at X = 0 or
    // X = GAMEPLAY_AREA_X, which should line up with the paddle column.
    const int paddle1_x = map_ball_x(GAMEPLAY_AREA_X);
    const int paddle2_x = map_ball_x(0);

    int ball_x = map_ball_x(state.axes[AXIS_BALL_X].position);
    int ball_y = map_centered_y(state.axes[AXIS_BALL_Y].position -
                                GAMEPLAY_AREA_Y / 2);
    int paddle1_y = map_centered_y(state.axes[AXIS_PADDLE1].position -
                                   PADDLE_CENTER);
    int paddle2_y = map_centered_y(state.axes[AXIS_PADDLE2].position -
                                   PADDLE_CENTER);

    // Nothing moved on screen; avoid clearing/redrawing the framebuffer.
    if (frame_drawn &&
        ball_x == last_ball_x && ball_y == last_ball_y &&
        paddle1_y == last_paddle1_y && paddle2_y == last_paddle2_y)
    {
        return;
    }

    if (frame_drawn)
    {
        fill_rect(last_ball_x - ball_half, last_ball_y - ball_half,
                  ball_half * 2, ball_half * 2, COLOR_BG);
        fill_rect(paddle1_x - paddle_width / 2, last_paddle1_y - paddle_half,
                  paddle_width, paddle_height, COLOR_BG);
        fill_rect(paddle2_x - paddle_width / 2, last_paddle2_y - paddle_half,
                  paddle_width, paddle_height, COLOR_BG);
    }

    fill_rect(paddle1_x - paddle_width / 2, paddle1_y - paddle_half,
              paddle_width, paddle_height, COLOR_PADDLE1);
    fill_rect(paddle2_x - paddle_width / 2, paddle2_y - paddle_half,
              paddle_width, paddle_height, COLOR_PADDLE2);
    fill_rect(ball_x - ball_half, ball_y - ball_half,
              ball_half * 2, ball_half * 2, COLOR_BALL);

    last_ball_x = ball_x;
    last_ball_y = ball_y;
    last_paddle1_y = paddle1_y;
    last_paddle2_y = paddle2_y;
    frame_drawn = true;
}

static void on_timer(void *user_data)
{
    (void)user_data;
    draw_frame();
}

static void init_axis(axis_t *axis,
                      const char *step_name,
                      const char *dir_name,
                      const char *home_name,
                      int32_t start_position,
                      int32_t home_position)
{
    axis->name = step_name;
    // Pull STEP/DIR down so they cannot float high and count a phantom step
    // before the Pico configures its PIO pins.
    axis->step = pin_init(step_name, INPUT_PULLDOWN);
    axis->dir = pin_init(dir_name, INPUT_PULLDOWN);
    axis->home = pin_init(home_name, INPUT_PULLUP);
    axis->position = start_position;
    axis->home_position = home_position;

    pin_watch_config_t step_config = {
        .user_data = axis,
        .edge = RISING,
        .pin_change = on_step,
    };

    if (!pin_watch(axis->step, &step_config))
    {
        printf("MechPong: could not watch %s\n", step_name);
    }

    pin_watch_config_t home_config = {
        .user_data = axis,
        .edge = FALLING,
        .pin_change = on_home,
    };

    if (!pin_watch(axis->home, &home_config))
    {
        printf("MechPong: could not watch %s\n", home_name);
    }
}

void chip_init(void)
{
    state.framebuffer = framebuffer_init(&state.width, &state.height);

    // The game teleports to these positions when a match starts from standby,
    // so starting the visualizer centered keeps it aligned with the firmware.
    init_axis(&state.axes[AXIS_BALL_X], "BALL_X_STEP", "BALL_X_DIR",
              "BALL_X_HOME", GAMEPLAY_AREA_X / 2, BALL_X_HOME_POS);
    init_axis(&state.axes[AXIS_BALL_Y], "BALL_Y_STEP", "BALL_Y_DIR",
              "BALL_Y_HOME", GAMEPLAY_AREA_Y / 2, BALL_Y_HOME_POS);
    init_axis(&state.axes[AXIS_PADDLE1], "PADDLE1_STEP", "PADDLE1_DIR",
              "PADDLE1_HOME", PADDLE_CENTER, PADDLE_HOME_POS);
    init_axis(&state.axes[AXIS_PADDLE2], "PADDLE2_STEP", "PADDLE2_DIR",
              "PADDLE2_HOME", PADDLE_CENTER, PADDLE_HOME_POS);

    timer_config_t timer_config = {
        .user_data = NULL,
        .callback = on_timer,
    };

    state.timer = timer_init(&timer_config);
    timer_start(state.timer, 33333, true); // ~30 frames/second

    draw_static();
    draw_frame();

    printf("MechPong playfield display %ux%u ready\n",
           state.width, state.height);
}
