#define DT_DRV_COMPAT nickey_glide

#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/input_processor.h>
#include <zmk/hid.h>

/* Same timing as the yuPad43 (IQS9151) driver: 10 ms steps, 60 ms window, 3 s at most. */
#define TICK_MS 10
#define WINDOW_MS 60
#define MAX_MS 3000
/* 35 ms in that driver. Two fingers rarely leave together, and this waits for both. */
#define STALE_MS 60
#define SAMPLES 24
#define Q8(v) ((int32_t)(v) * 256)

struct sample {
    int64_t ms;
    int16_t x, y;
};

struct glide_config {
    bool cursor, scroll;
    int cursor_decay, scroll_decay, scroll_gain, cursor_min, scroll_min;
};

struct glide_data {
    const struct device *dev;
    const struct device *source;
    struct k_work_delayable work;
    struct k_spinlock lock;
    struct sample samples[SAMPLES];
    uint8_t count, head;
    bool touching, scrolled, pressed, running, scroll_glide;
    int32_t vx, vy, ax, ay;
    int elapsed;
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

/* Called with the lock held. Returns true when a glide should start. */
static bool launch(struct glide_data *d, const struct glide_config *cfg, int64_t now) {
    if (d->pressed || !(d->scrolled ? cfg->scroll : cfg->cursor)) {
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

static int observe(const struct device *dev, struct input_event *evt, uint32_t param1,
                   uint32_t param2, struct zmk_input_processor_state *state) {
    struct glide_data *d = dev->data;
    int64_t now = k_uptime_get();
    bool start = false;

    k_spinlock_key_t key = k_spin_lock(&d->lock);
    if (evt->type == INPUT_EV_KEY && evt->code == INPUT_BTN_TOUCH) {
        if (evt->value) {
            d->source = evt->dev;
            d->touching = true;
            d->running = d->scrolled = d->pressed = false;
            clear_samples(d);
        } else if (d->touching) {
            d->touching = false;
            start = launch(d, dev->config, now);
            clear_samples(d);
        }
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
    return ZMK_INPUT_PROC_CONTINUE;
}

static int glide_init(const struct device *dev) {
    struct glide_data *d = dev->data;
    d->dev = dev;
    k_work_init_delayable(&d->work, tick);
    return 0;
}

static const struct zmk_input_processor_driver_api api = {.handle_event = observe};

#define GLIDE_INST(n)                                                                              \
    static struct glide_data data_##n;                                                             \
    static const struct glide_config config_##n = {                                                \
        .cursor = DT_INST_PROP(n, cursor),                                                         \
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .cursor_decay = DT_INST_PROP(n, cursor_decay),                                             \
        .scroll_decay = DT_INST_PROP(n, scroll_decay),                                             \
        .scroll_gain = DT_INST_PROP(n, scroll_gain_percent),                                       \
        .cursor_min = DT_INST_PROP(n, cursor_min_speed),                                           \
        .scroll_min = DT_INST_PROP(n, scroll_min_speed),                                           \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, glide_init, NULL, &data_##n, &config_##n, POST_KERNEL,                \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &api);

DT_INST_FOREACH_STATUS_OKAY(GLIDE_INST)
