/*
 * The display's status screen in portrait (CONFIG_ODYSSEY_OLED_PORTRAIT=y): 32 pixels wide, 128 tall.
 *
 * The display driver can't rotate. So the screen is drawn on a hidden 32x128 canvas, then copied, turned by
 * 90 degrees, to the visible 128x32 one.
 *
 * Top to bottom, spread over the full height with the same space above, between and below them:
 *   left half:  USB or Bluetooth computer number, connected or not, battery, layer, caps lock (only when on)
 *   right half: battery, connected to the left half or not
 */

#include <zephyr/kernel.h>
#include <lvgl.h>

#include <zmk/display.h>
#include <zmk/event_manager.h>
#include <zmk/battery.h>
#include <zmk/usb.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>

#define CENTRAL (!IS_ENABLED(CONFIG_ZMK_SPLIT) || IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL))

#if CENTRAL
#include <zmk/ble.h>
#include <zmk/endpoints.h>
#include <zmk/keymap.h>
#include <zmk/events/endpoint_changed.h>
#include <zmk/events/ble_active_profile_changed.h>
#include <zmk/events/layer_state_changed.h>
#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)
#include <dt-bindings/zmk/hid_indicators.h>
#include <zmk/hid_indicators.h>
#include <zmk/events/hid_indicators_changed.h>
#endif
#else
#include <zmk/split/bluetooth/peripheral.h>
#include <zmk/events/split_peripheral_status_changed.h>
#endif

#define W 32  /* portrait width = panel height */
#define H 128 /* portrait height = panel width */
#define CF LV_COLOR_FORMAT_L8 /* smallest format lv_draw_sw_rotate handles */
#define BUF_SIZE LV_CANVAS_BUF_SIZE(W, H, 8, LV_DRAW_BUF_STRIDE_ALIGN)

#define ICON_H 14                     /* a line of montserrat_12 icons */
#define TEXT_H 8                      /* a line of unscii_8 text, 4 characters wide */
#define ICONS_H (ICON_H + 2 + ICON_H) /* two lines of icons */
#define BATTERY_H (ICON_H + 4 + TEXT_H)
#define CAPS_H 16
#define LAYER_MAX 16 /* characters of the layer name: 4 lines */

/* the same colours as ZMK's own screen */
#define BG lv_color_white()
#define FG lv_color_black()

struct status {
    uint8_t battery;
    bool charging;
#if CENTRAL
    bool usb;       /* connected by USB, not Bluetooth */
    bool connected; /* to the computer */
    bool bonded;    /* paired with a Bluetooth computer */
    int profile;
    char layer[LAYER_MAX + 1]; /* its name, or L and its number */
    bool caps;
#else
    bool connected; /* to the left half */
#endif
};

static uint8_t portrait_buf[BUF_SIZE];
static uint8_t panel_buf[BUF_SIZE];
static lv_obj_t *portrait; /* hidden, drawn in portrait */
static lv_obj_t *panel;    /* visible, the rotated copy */

static void draw_text(int y, int h, const lv_font_t *font, lv_color_t color, const char *txt) {
    lv_layer_t layer;
    lv_draw_label_dsc_t dsc;
    lv_area_t area = {0, y, W - 1, y + h - 1};

    lv_canvas_init_layer(portrait, &layer);
    lv_draw_label_dsc_init(&dsc);
    dsc.color = color;
    dsc.font = font;
    dsc.align = LV_TEXT_ALIGN_CENTER;
    dsc.text = txt;
    lv_draw_label(&layer, &dsc, &area);
    lv_canvas_finish_layer(portrait, &layer);
}

static void draw_rect(int x, int y, int w, int h, lv_color_t color) {
    lv_layer_t layer;
    lv_draw_rect_dsc_t dsc;
    lv_area_t area = {x, y, x + w - 1, y + h - 1};

    lv_canvas_init_layer(portrait, &layer);
    lv_draw_rect_dsc_init(&dsc);
    dsc.bg_color = color;
    lv_draw_rect(&layer, &dsc, &area);
    lv_canvas_finish_layer(portrait, &layer);
}

/* battery icon (or charging bolt) and percentage */
static void draw_battery(int y, const struct status *s) {
    char pct[8];
    const char *icon = s->charging          ? LV_SYMBOL_CHARGE
                       : s->battery > 80    ? LV_SYMBOL_BATTERY_FULL
                       : s->battery > 55    ? LV_SYMBOL_BATTERY_3
                       : s->battery > 30    ? LV_SYMBOL_BATTERY_2
                       : s->battery > 10    ? LV_SYMBOL_BATTERY_1
                                            : LV_SYMBOL_BATTERY_EMPTY;

    snprintf(pct, sizeof(pct), "%u%%", s->battery);
    draw_text(y, 14, &lv_font_montserrat_12, FG, icon);
    draw_text(y + 18, 8, &lv_font_unscii_8, FG, pct);
}

#if CENTRAL
/* the computer: USB or Bluetooth and its number; under it OK: connected, X: paired but not connected, arrows:
 * ready to pair */
static void draw_computer(int y, const struct status *s) {
    char out[16];

    if (s->usb) {
        snprintf(out, sizeof(out), "%s", LV_SYMBOL_USB);
    } else {
        snprintf(out, sizeof(out), "%s%d", LV_SYMBOL_BLUETOOTH, s->profile + 1);
    }
    draw_text(y, ICON_H, &lv_font_montserrat_12, FG, out);
    draw_text(y + ICON_H + 2, ICON_H, &lv_font_montserrat_12, FG,
              s->connected ? LV_SYMBOL_OK : (s->usb || s->bonded) ? LV_SYMBOL_CLOSE : LV_SYMBOL_REFRESH);
}

/* how tall the layer name is, 4 characters per line */
static int layer_height(const struct status *s) {
    lv_point_t size;

    lv_text_get_size(&size, s->layer, &lv_font_unscii_8, 0, 0, W, LV_TEXT_FLAG_NONE);
    return size.y;
}

static void draw_layer(int y, const struct status *s) {
    draw_text(y, layer_height(s), &lv_font_unscii_8, FG, s->layer);
}

static void draw_caps(int y, const struct status *s) {
    draw_rect(0, y, W, CAPS_H, FG);
    draw_text(y + (CAPS_H - TEXT_H) / 2, TEXT_H, &lv_font_unscii_8, BG, "CAPS");
}
#else
/* the link to the left half: Bluetooth, and under it connected or not */
static void draw_link(int y, const struct status *s) {
    draw_text(y, ICON_H, &lv_font_montserrat_12, FG, LV_SYMBOL_BLUETOOTH);
    draw_text(y + ICON_H + 2, ICON_H, &lv_font_montserrat_12, FG, s->connected ? LV_SYMBOL_OK : LV_SYMBOL_CLOSE);
}
#endif

/* one item of the screen */
struct row {
    int h;
    bool line; /* a line in the middle of the space above it */
    void (*draw)(int y, const struct status *s);
};

/* the rows, top to bottom, with the same space above the first, between them and below the last */
static void draw_rows(const struct row *rows, int n, const struct status *s) {
    int space = H;
    int y = 0;

    for (int i = 0; i < n; i++) {
        space -= rows[i].h;
    }
    for (int i = 0; i < n; i++) {
        int top = y + space * (i + 1) / (n + 1);

        if (rows[i].line) {
            draw_rect(4, (y + space * i / (n + 1) + top) / 2, W - 8, 1, FG);
        }
        rows[i].draw(top, s);
        y += rows[i].h;
    }
}

static void redraw(struct status s) {
    lv_canvas_fill_bg(portrait, BG, LV_OPA_COVER);

#if CENTRAL
    const struct row rows[] = {
        {ICONS_H, false, draw_computer},
        {BATTERY_H, true, draw_battery},
        {layer_height(&s), true, draw_layer},
        {CAPS_H, false, draw_caps},
    };

    draw_rows(rows, s.caps ? 4 : 3, &s);
#else
    const struct row rows[] = {
        {BATTERY_H, false, draw_battery},
        {ICONS_H, true, draw_link},
    };

    draw_rows(rows, 2, &s);
#endif

    lv_draw_sw_rotate(lv_canvas_get_draw_buf(portrait)->data, lv_canvas_get_draw_buf(panel)->data,
                      W, H, lv_draw_buf_width_to_stride(W, CF), lv_draw_buf_width_to_stride(H, CF),
                      LV_DISPLAY_ROTATION_90, CF);
    lv_obj_invalidate(panel);
}

static struct status get_status(const zmk_event_t *eh) {
    struct status s = {
        .battery = zmk_battery_state_of_charge(),
        .charging = zmk_usb_is_powered(),
#if CENTRAL
#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)
        .caps = (zmk_hid_indicators_get_current_profile() & HID_INDICATOR_CAPS_LOCK) != 0,
#endif
#else
        .connected = zmk_split_bt_peripheral_is_connected(),
#endif
    };

#if CENTRAL
    s.usb = zmk_endpoint_get_selected().transport == ZMK_TRANSPORT_USB;
    zmk_keymap_layer_index_t layer = zmk_keymap_highest_layer_active();
    const char *name = zmk_keymap_layer_name(zmk_keymap_layer_index_to_id(layer));

    if (name == NULL || name[0] == '\0') {
        snprintf(s.layer, sizeof(s.layer), "L%u", layer);
    } else {
        snprintf(s.layer, sizeof(s.layer), "%s", name);
    }
    if (s.usb) {
        s.connected = zmk_usb_is_hid_ready();
    } else {
#if IS_ENABLED(CONFIG_ZMK_BLE)
        s.profile = zmk_ble_active_profile_index();
        s.connected = zmk_ble_active_profile_is_connected();
        s.bonded = !zmk_ble_active_profile_is_open();
#endif
    }
#endif
    return s;
}

/* on any event, read the whole status again and redraw */
ZMK_DISPLAY_WIDGET_LISTENER(odyssey_status, struct status, redraw, get_status)
ZMK_SUBSCRIPTION(odyssey_status, zmk_battery_state_changed);
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
ZMK_SUBSCRIPTION(odyssey_status, zmk_usb_conn_state_changed);
#endif
#if CENTRAL
ZMK_SUBSCRIPTION(odyssey_status, zmk_endpoint_changed);
ZMK_SUBSCRIPTION(odyssey_status, zmk_layer_state_changed);
#if IS_ENABLED(CONFIG_ZMK_BLE)
ZMK_SUBSCRIPTION(odyssey_status, zmk_ble_active_profile_changed);
#endif
#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)
ZMK_SUBSCRIPTION(odyssey_status, zmk_hid_indicators_changed);
#endif
#else
ZMK_SUBSCRIPTION(odyssey_status, zmk_split_peripheral_status_changed);
#endif

lv_obj_t *zmk_display_status_screen(void) {
    lv_obj_t *screen = lv_obj_create(NULL);

    lv_obj_set_style_bg_color(screen, BG, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    portrait = lv_canvas_create(screen);
    lv_canvas_set_buffer(portrait, portrait_buf, W, H, CF);
    lv_obj_add_flag(portrait, LV_OBJ_FLAG_HIDDEN);

    panel = lv_canvas_create(screen);
    lv_canvas_set_buffer(panel, panel_buf, H, W, CF);
    lv_obj_align(panel, LV_ALIGN_TOP_LEFT, 0, 0);

    odyssey_status_init();
    return screen;
}
