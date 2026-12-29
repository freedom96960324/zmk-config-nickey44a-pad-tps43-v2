#define DT_DRV_COMPAT nickey_glide

#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/input_processor.h>
#include <zmk/hid.h>
#include <zmk/keymap.h>

/* Same timing as the yuPad43 (IQS9151) driver: 10 ms steps, 60 ms window, 3 s at most. */
#define TICK_MS 10
#define WINDOW_MS 60
#define MAX_MS 3000
/* 35 ms in that driver. Two fingers rarely leave together, and this waits for both. */
#define STALE_MS 60
#define SAMPLES 24
#define Q8(v) ((int32_t)(v) * 256)

/* Tap handling follows the IQS9151 driver: a tap holds the left button for a
 * moment, so touching again keeps it down (tap, then drag to select). */
#define TAP_GAP_MS 160
#define TAP_MS 250
#define TAP_MOVE 60
#define CHIP_TAP_MS 80
#define LOCK_START 24
#define LOCK_SWITCH 120
/* Presses made here carry 2, so they are never mistaken for a pad tap. */
#define OWN_PRESS 2
/* Sent by drag_modifiers when the left half disconnects. */
#define DRAG_CANCEL 0x41

enum { DO_RELEASE = BIT(0), DO_CLICK = BIT(1), DO_HOLD = BIT(2) };

struct sample {
    int64_t ms;
    int16_t x, y;
};

struct glide_config {
    bool cursor, scroll, tap_drag, axis_lock;
    int hold_ms, still_layer;
    int cursor_decay, scroll_decay, scroll_gain, cursor_min, scroll_min;
};

struct glide_data {
    const struct device *dev;
    const struct device *source;
    struct k_work_delayable work;
    struct k_spinlock lock;
    struct sample samples[SAMPLES];
    uint8_t count, head;
    bool touching, moved, scrolled, pressed, running, scroll_glide;
    int32_t vx, vy, ax, ay;
    int elapsed;

    struct k_work_delayable button_work;
    struct k_work_delayable hold_work;
    uint8_t todo;
    /* tap: button down after a tap. second: finger is back. held: resting finger. */
    bool tap, second, held, swallow;
    int64_t down_ms, ignore_until;
    int32_t dx, dy;
    uint16_t axis;
    int32_t lock_x, lock_y, off_axis;
};

static void clear_samples(struct glide_data *d) { d->count = d->head = 0; }

static void push(struct glide_data *d, int64_t now, int x, int y) {
    struct sample *last = &d->samples[(d->head + SAMPLES - 1) % SAMPLES];
    if (d->count && last->ms == now) {
        last->x += x;
        last->y += y;
        return;
    }
    d->samples[d->head] = (struct sample){.ms = now, .x = x, .y = y};
    d->head = (d->head + 1) % SAMPLES;
    d->count = MIN(d->count + 1, SAMPLES);
}

/* Layers such as a slow layer can keep the scroll from gliding. */
static bool scroll_glides(const struct glide_config *cfg) {
    return cfg->scroll && !(cfg->still_layer >= 0 && zmk_keymap_layer_active(cfg->still_layer));
}

/* Called with the lock held. Returns true when a glide should start. */
static bool launch(struct glide_data *d, const struct glide_config *cfg, int64_t now) {
    if (d->pressed || !(d->scrolled ? scroll_glides(cfg) : cfg->cursor)) {
        return false;
    }
    int32_t x = 0, y = 0;
    int64_t newest = 0, oldest = 0;
    int used = 0;
    for (int i = 1; i <= d->count; i++) {
        const struct sample *s = &d->samples[(d->head + SAMPLES - i) % SAMPLES];
        if (now - s->ms > WINDOW_MS) {
            break;
        }
        if (!used++) {
            newest = s->ms;
        }
        oldest = s->ms;
        x += s->x;
        y += s->y;
    }
    if (used < (d->scrolled ? 1 : 2) || now - newest > STALE_MS) {
        return false;
    }
    int32_t span = MAX((int32_t)(newest - oldest), TICK_MS);
    if ((abs(x) + abs(y)) * TICK_MS / span < (d->scrolled ? cfg->scroll_min : cfg->cursor_min)) {
        return false;
    }
    int gain = d->scrolled ? cfg->scroll_gain : 100;
    d->vx = Q8(x) * TICK_MS / span * gain / 100;
    d->vy = Q8(y) * TICK_MS / span * gain / 100;
    d->ax = d->ay = 0;
    d->elapsed = 0;
    d->scroll_glide = d->scrolled;
    d->running = true;
    return true;
}

static void tick(struct k_work *work) {
    struct glide_data *d =
        CONTAINER_OF(k_work_delayable_from_work(work), struct glide_data, work);
    const struct glide_config *cfg = d->dev->config;
    int x = 0, y = 0;
    bool scroll, again = false;

    k_spinlock_key_t key = k_spin_lock(&d->lock);
    scroll = d->scroll_glide;
    if (d->running && scroll && !scroll_glides(cfg)) {
        d->running = false;
    }
    if (d->running && !scroll && zmk_hid_get_mouse_report()->body.buttons) {
        d->running = false; /* Never pull a drag away from its target. */
    }
    if (d->running) {
        int decay = scroll ? cfg->scroll_decay : cfg->cursor_decay;
        int32_t stop = Q8(scroll ? 1 : 2);
        d->ax += d->vx;
        d->ay += d->vy;
        x = d->ax / 256;
        y = d->ay / 256;
        d->ax -= Q8(x);
        d->ay -= Q8(y);
        d->vx = (int64_t)d->vx * decay / 1000;
        d->vy = (int64_t)d->vy * decay / 1000;
        d->elapsed += TICK_MS;
        d->running = d->elapsed < MAX_MS && (abs(d->vx) >= stop || abs(d->vy) >= stop);
        again = d->running;
    }
    k_spin_unlock(&d->lock, key);

    /* Send raw counts back through the listener, so layers still set the speed. */
    if (x || y) {
        if (scroll) {
            if (x) {
                input_report_rel(d->source, INPUT_REL_HWHEEL, x, !y, K_NO_WAIT);
            }
            if (y) {
                input_report_rel(d->source, INPUT_REL_WHEEL, y, true, K_NO_WAIT);
            }
        } else {
            input_report_rel(d->source, INPUT_REL_X, x, false, K_NO_WAIT);
            input_report_rel(d->source, INPUT_REL_Y, y, true, K_NO_WAIT);
        }
    }
    if (again) {
        k_work_reschedule(&d->work, K_MSEC(TICK_MS));
    }
}

/* input_report_key() would turn the value into 1. */
static void press(const struct device *source) {
    input_report(source, INPUT_EV_KEY, INPUT_BTN_0, OWN_PRESS, true, K_MSEC(100));
}

/* Button events go out from the work queue, never from inside the listener. */
static void send_buttons(struct k_work *work) {
    struct glide_data *d =
        CONTAINER_OF(k_work_delayable_from_work(work), struct glide_data, button_work);
    k_spinlock_key_t key = k_spin_lock(&d->lock);
    uint8_t todo = d->todo;
    d->todo = 0;
    if (d->tap && !d->second && !todo) {
        /* No second touch came: this was a plain tap. */
        d->tap = false;
        todo = DO_RELEASE;
    } else if (d->tap && !d->second) {
        k_work_reschedule(&d->button_work, K_MSEC(TAP_GAP_MS));
    }
    k_spin_unlock(&d->lock, key);

    if (todo & DO_HOLD) {
        press(d->source);
    }
    if (todo & DO_RELEASE) {
        input_report_key(d->source, INPUT_BTN_0, 0, true, K_MSEC(100));
    }
    if (todo & DO_CLICK) {
        press(d->source);
        input_report_key(d->source, INPUT_BTN_0, 0, true, K_MSEC(100));
    }
}

static void hold_timeout(struct k_work *work) {
    struct glide_data *d =
        CONTAINER_OF(k_work_delayable_from_work(work), struct glide_data, hold_work);
    k_spinlock_key_t key = k_spin_lock(&d->lock);
    bool hold = d->touching && !d->tap && !d->held && !d->scrolled && !d->moved;
    if (hold) {
        d->held = d->pressed = true;
        d->todo |= DO_HOLD;
    }
    k_spin_unlock(&d->lock, key);
    if (hold) {
        k_work_reschedule(&d->button_work, K_NO_WAIT);
    }
}

/* Lock held. Returns the actions to send. */
static uint8_t release_touch(struct glide_data *d, int64_t now) {
    uint8_t todo = 0;
    if (d->held) {
        todo = DO_RELEASE;
        d->ignore_until = now + CHIP_TAP_MS;
    } else if (d->second) {
        todo = DO_RELEASE;
        if (!d->moved && now - d->down_ms <= TAP_MS) {
            todo |= DO_CLICK; /* Two quick taps: a double click. */
        }
        d->ignore_until = now + CHIP_TAP_MS;
    }
    if (todo) {
        d->held = d->second = d->tap = false;
    }
    return todo;
}

/* Lock held. Keep a scroll on one axis without delaying it. */
static void lock_axis(struct glide_data *d, struct input_event *evt) {
    int32_t size = abs(evt->value);
    if (!d->axis) {
        *(evt->code == INPUT_REL_HWHEEL ? &d->lock_x : &d->lock_y) += size;
        if (d->lock_x + d->lock_y < LOCK_START) {
            evt->value = 0;
            return;
        }
        d->axis = d->lock_x > d->lock_y ? INPUT_REL_HWHEEL : INPUT_REL_WHEEL;
        d->off_axis = 0;
    }
    if (evt->code == d->axis) {
        d->off_axis = 0;
        return;
    }
    d->off_axis += size;
    if (d->off_axis >= LOCK_SWITCH) {
        d->axis = evt->code;
        d->off_axis = 0;
    } else {
        evt->value = 0;
    }
}

static int observe(const struct device *dev, struct input_event *evt, uint32_t param1,
                   uint32_t param2, struct zmk_input_processor_state *state) {
    struct glide_data *d = dev->data;
    const struct glide_config *cfg = dev->config;
    int64_t now = k_uptime_get();
    bool start = false, stop = false, arm_hold = false, disarm_hold = false;
    int button_delay = -1;

    k_spinlock_key_t key = k_spin_lock(&d->lock);
    if (evt->type == INPUT_EV_KEY && evt->code == INPUT_BTN_TOUCH) {
        if (evt->value) {
            d->source = evt->dev;
            d->touching = true;
            d->running = d->scrolled = d->pressed = false;
            clear_samples(d);
            d->down_ms = now;
            d->dx = d->dy = 0;
            d->moved = false;
            d->axis = 0;
            d->lock_x = d->lock_y = 0;
            if (d->tap) {
                d->second = d->pressed = true;
            } else {
                arm_hold = cfg->hold_ms > 0;
            }
        } else if (d->touching) {
            d->touching = false;
            disarm_hold = true;
            uint8_t todo = release_touch(d, now);
            if (todo) {
                d->todo |= todo;
                button_delay = 0;
            }
            start = launch(d, cfg, now);
            clear_samples(d);
        }
    } else if (evt->type == INPUT_EV_MSC && evt->code == DRAG_CANCEL) {
        d->touching = d->running = false;
        disarm_hold = true;
        if (d->tap || d->held) {
            d->tap = d->second = d->held = false;
            d->todo |= DO_RELEASE;
            button_delay = 0;
        }
    } else if (cfg->tap_drag && evt->type == INPUT_EV_KEY && evt->code == INPUT_BTN_0 &&
               evt->value == 1 && !d->touching) {
        /* A tap reported by the pad. Its release follows at once: replace it. */
        d->source = evt->dev;
        d->swallow = true;
        d->running = false;
        if (now < d->ignore_until) {
            stop = true;
        } else {
            d->tap = true;
            d->second = false;
            button_delay = TAP_GAP_MS;
        }
    } else if (d->swallow && evt->type == INPUT_EV_KEY && evt->code == INPUT_BTN_0 &&
               !evt->value) {
        d->swallow = false;
        stop = true;
    } else if (evt->type == INPUT_EV_KEY) {
        if (evt->value) {
            d->pressed = true;
            d->running = false;
        }
    } else if (evt->type == INPUT_EV_REL && d->touching && evt->value) {
        bool wheel = evt->code == INPUT_REL_WHEEL || evt->code == INPUT_REL_HWHEEL;
        if (wheel && !d->scrolled) {
            d->scrolled = true;
            clear_samples(d);
        }
        if (!wheel) {
            *(evt->code == INPUT_REL_X ? &d->dx : &d->dy) += evt->value;
            if (abs(d->dx) > TAP_MOVE || abs(d->dy) > TAP_MOVE) {
                d->moved = true;
            }
        } else if (d->second) {
            /* Two fingers after a tap: scroll, do not drag. */
            d->tap = d->second = false;
            d->todo |= DO_RELEASE;
            button_delay = 0;
        }
        if (wheel && cfg->axis_lock) {
            lock_axis(d, evt);
        }
        if (wheel) {
            push(d, now, evt->code == INPUT_REL_HWHEEL ? evt->value : 0,
                 evt->code == INPUT_REL_WHEEL ? evt->value : 0);
        } else if (!d->scrolled && (evt->code == INPUT_REL_X || evt->code == INPUT_REL_Y)) {
            push(d, now, evt->code == INPUT_REL_X ? evt->value : 0,
                 evt->code == INPUT_REL_Y ? evt->value : 0);
        }
    }
    k_spin_unlock(&d->lock, key);

    if (start) {
        k_work_reschedule(&d->work, K_MSEC(TICK_MS));
    }
    if (disarm_hold) {
        k_work_cancel_delayable(&d->hold_work);
    } else if (arm_hold) {
        k_work_reschedule(&d->hold_work, K_MSEC(cfg->hold_ms));
    }
    if (button_delay >= 0) {
        k_work_reschedule(&d->button_work, K_MSEC(button_delay));
    }
    return stop ? ZMK_INPUT_PROC_STOP : ZMK_INPUT_PROC_CONTINUE;
}

static int glide_init(const struct device *dev) {
    struct glide_data *d = dev->data;
    d->dev = dev;
    k_work_init_delayable(&d->work, tick);
    k_work_init_delayable(&d->button_work, send_buttons);
    k_work_init_delayable(&d->hold_work, hold_timeout);
    return 0;
}

static const struct zmk_input_processor_driver_api api = {.handle_event = observe};

#define GLIDE_INST(n)                                                                              \
    static struct glide_data data_##n;                                                             \
    static const struct glide_config config_##n = {                                                \
        .cursor = DT_INST_PROP(n, cursor),                                                         \
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .tap_drag = DT_INST_PROP(n, tap_drag),                                                     \
        .axis_lock = DT_INST_PROP(n, axis_lock),                                                   \
        .hold_ms = DT_INST_PROP(n, hold_ms),                                                       \
        .still_layer = DT_INST_PROP(n, scroll_still_layer),                                        \
        .cursor_decay = DT_INST_PROP(n, cursor_decay),                                             \
        .scroll_decay = DT_INST_PROP(n, scroll_decay),                                             \
        .scroll_gain = DT_INST_PROP(n, scroll_gain_percent),                                       \
        .cursor_min = DT_INST_PROP(n, cursor_min_speed),                                           \
        .scroll_min = DT_INST_PROP(n, scroll_min_speed),                                           \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, glide_init, NULL, &data_##n, &config_##n, POST_KERNEL,                \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &api);

DT_INST_FOREACH_STATUS_OKAY(GLIDE_INST)
