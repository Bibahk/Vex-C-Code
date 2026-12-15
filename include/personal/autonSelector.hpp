#pragma once
#include "main.h"
#include "liblvgl/lvgl.h"
#include "liblvgl/core/lv_obj.h"
#include "liblvgl/core/lv_obj_pos.h"
#include "liblvgl/core/lv_obj_style.h"
#include "liblvgl/misc/lv_area.h"
#include "liblvgl/misc/lv_event.h"
#include "liblvgl/misc/lv_palette.h"
#include "liblvgl/misc/lv_timer.h"
#include "liblvgl/misc/lv_types.h"
#include "liblvgl/widgets/button/lv_button.h"
#include "liblvgl/widgets/label/lv_label.h"
#include "pros/misc.h"
#include "pros/misc.hpp"

enum class ActiveUiPage {
    Splash,
    Home,
    Auton,
    Stats
};

inline lv_obj_t* SplashScreen = nullptr;
inline lv_obj_t* HomeScreen = nullptr;
inline lv_obj_t* AutonScreen = nullptr;
inline lv_obj_t* StatsScreen = nullptr;
inline lv_obj_t* AutonStatusLabel = nullptr;
inline lv_timer_t* SplashTimer = nullptr;

inline ActiveUiPage CurrentUiPage = ActiveUiPage::Splash;
inline int SelectedAutonIndex = 3; // Matches Auto::LQRight by default

inline constexpr const char* AUTON_NAMES[] = {
    "FourPin",
    "Left",
    "Skills",
    "LQRight",
    "RQLeft",
    "Tune",
    "None"
};
inline constexpr int AUTON_COUNT = sizeof(AUTON_NAMES) / sizeof(AUTON_NAMES[0]);

inline void RefreshAutonLabel() {
    if (!AutonStatusLabel) return;
    if (SelectedAutonIndex < 0) SelectedAutonIndex = AUTON_COUNT - 1;
    if (SelectedAutonIndex >= AUTON_COUNT) SelectedAutonIndex = 0;
    lv_label_set_text_fmt(AutonStatusLabel, "Selected Auton: %s", AUTON_NAMES[SelectedAutonIndex]);
}

inline void OpenUiPage(ActiveUiPage page) {
    if (page != ActiveUiPage::Splash && SplashTimer) {
        lv_timer_delete(SplashTimer);
        SplashTimer = nullptr;
    }

    CurrentUiPage = page;
    if (page == ActiveUiPage::Splash && SplashScreen) {
        lv_screen_load(SplashScreen);
    } else if (page == ActiveUiPage::Home && HomeScreen) {
        lv_screen_load(HomeScreen);
    } else if (page == ActiveUiPage::Auton && AutonScreen) {
        RefreshAutonLabel();
        lv_screen_load(AutonScreen);
    } else if (page == ActiveUiPage::Stats && StatsScreen) {
        lv_screen_load(StatsScreen);
    }
}

inline void HandleUiDpadInput(pros::Controller& ctrl) {
    if (ctrl.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        if (CurrentUiPage == ActiveUiPage::Stats) {
            OpenUiPage(ActiveUiPage::Home);
        } else {
            OpenUiPage(ActiveUiPage::Auton);
        }
    } else if (ctrl.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
        if (CurrentUiPage == ActiveUiPage::Auton) {
            OpenUiPage(ActiveUiPage::Home);
        } else {
            OpenUiPage(ActiveUiPage::Stats);
        }
    }
}

inline lv_obj_t* MakeCurvedBtn(
    lv_obj_t* parent,
    const char* text,
    int x,
    int y,
    int w,
    int h,
    lv_color_t fillColor,
    lv_color_t borderColor,
    lv_event_cb_t cb
) {
    lv_obj_t* btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);

    lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn, fillColor, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(btn, 2, LV_PART_MAIN);
    lv_obj_set_style_border_color(btn, borderColor, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(btn, 0, LV_PART_MAIN);

    lv_obj_set_style_bg_color(btn, lv_color_darken(fillColor, 35), LV_STATE_PRESSED);
    lv_obj_set_style_translate_y(btn, 2, LV_STATE_PRESSED);

    if (cb) lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, nullptr);

    lv_obj_t* lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, lv_color_white(), LV_PART_MAIN);
    lv_obj_center(lbl);
    return btn;
}

inline void StyleScreenBg(lv_obj_t* scr, lv_color_t bgColor) {
    lv_obj_set_style_bg_color(scr, bgColor, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
}

inline void MakeCloudPuff(lv_obj_t* parent, int x, int y, int w, int h, int radius) {
    lv_obj_t* puff = lv_obj_create(parent);
    lv_obj_set_pos(puff, x, y);
    lv_obj_set_size(puff, w, h);
    lv_obj_set_style_radius(puff, radius, LV_PART_MAIN);
    lv_obj_set_style_bg_color(puff, lv_color_white(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(puff, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(puff, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(puff, 0, LV_PART_MAIN);
    lv_obj_remove_flag(puff, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(puff, LV_OBJ_FLAG_CLICKABLE);
}

inline void CreateDaydreamSplashScreen(lv_color_t bgDark) {
    SplashScreen = lv_obj_create(nullptr);
    StyleScreenBg(SplashScreen, bgDark);
    lv_obj_remove_flag(SplashScreen, LV_OBJ_FLAG_SCROLLABLE);

    // Centered container for the cloud + our logo (480x240 V5 Brain screen)
    lv_obj_t* logoBox = lv_obj_create(SplashScreen);
    lv_obj_set_size(logoBox, 300, 165);
    lv_obj_center(logoBox);
    lv_obj_set_style_bg_opa(logoBox, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(logoBox, 0, LV_PART_MAIN);
    lv_obj_remove_flag(logoBox, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(logoBox, LV_OBJ_FLAG_CLICKABLE);

    // white cloud with 3 puffs and a wide base, centered in the logoBox
    MakeCloudPuff(logoBox, 52, 52, 74, 74, LV_RADIUS_CIRCLE);    // Left puff
    MakeCloudPuff(logoBox, 96, 20, 102, 102, LV_RADIUS_CIRCLE);  // Top-center main puff
    MakeCloudPuff(logoBox, 168, 46, 80, 80, LV_RADIUS_CIRCLE);   // Right puff
    MakeCloudPuff(logoBox, 42, 74, 216, 62, 31);                 // Wide cloud base

    // daydream text logo below the cloud, centered in the box
    lv_obj_t* logoText = lv_label_create(logoBox);
    lv_label_set_text(logoText, "daydream");
    lv_obj_set_style_text_color(logoText, lv_color_hex(0xFF6B00), LV_PART_MAIN);
    lv_obj_set_style_text_font(logoText, &lv_font_montserrat_24, LV_PART_MAIN);
    lv_obj_align(logoText, LV_ALIGN_CENTER, 0, 16);

    // Tap anywhere on the  screen to jump straight to Home
    lv_obj_add_event_cb(SplashScreen, [](lv_event_t* e) {
        if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
            OpenUiPage(ActiveUiPage::Home);
        }
    }, LV_EVENT_CLICKED, nullptr);
}

inline void StartSplashToHomeTimer(uint32_t durationMs = 2200) {
    if (SplashTimer) {
        lv_timer_delete(SplashTimer);
        SplashTimer = nullptr;
    }
    SplashTimer = lv_timer_create([](lv_timer_t* timer) {
        lv_timer_delete(timer);
        SplashTimer = nullptr;
        if (CurrentUiPage == ActiveUiPage::Splash) {
            OpenUiPage(ActiveUiPage::Home);
        }
    }, durationMs, nullptr);
    lv_timer_set_repeat_count(SplashTimer, 1);
}

inline void CreateHomeAndAutonScreens() {
    const lv_color_t bgDark = lv_color_hex(0x12161F);
    const lv_color_t accentOrange = lv_color_hex(0xFF6B00);
    const lv_color_t accentBlue = lv_palette_main(LV_PALETTE_BLUE);
    const lv_color_t accentTeal = lv_palette_main(LV_PALETTE_TEAL);
    const lv_color_t neutralBtn = lv_color_hex(0x283142);
    const lv_color_t lightBorder = lv_color_hex(0x475569);

    // --- Daydream Splash Screen ---
    CreateDaydreamSplashScreen(bgDark);

    // --- Home Screen ---
    HomeScreen = lv_obj_create(nullptr);
    StyleScreenBg(HomeScreen, bgDark);

    lv_obj_t* homeTitle = lv_label_create(HomeScreen);
    lv_obj_set_pos(homeTitle, 24, 18);
    lv_obj_set_style_text_color(homeTitle, lv_color_white(), LV_PART_MAIN);
    lv_label_set_text(homeTitle, "daydream  |  D-Pad: Left Stats / Right Auton");

    MakeCurvedBtn(
        HomeScreen, "Auton", 44, 76, 185, 92,
        accentOrange, lv_color_hex(0xFF9E44),
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                OpenUiPage(ActiveUiPage::Auton);
            }
        }
    );

    MakeCurvedBtn(
        HomeScreen, "Stats", 251, 76, 185, 92,
        accentTeal, lv_palette_lighten(LV_PALETTE_TEAL, 1),
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                OpenUiPage(ActiveUiPage::Stats);
            }
        }
    );

    // --- Auton Screen ---
    AutonScreen = lv_obj_create(nullptr);
    StyleScreenBg(AutonScreen, bgDark);

    AutonStatusLabel = lv_label_create(AutonScreen);
    lv_obj_set_pos(AutonStatusLabel, 24, 22);
    lv_obj_set_style_text_color(AutonStatusLabel, lv_color_white(), LV_PART_MAIN);
    RefreshAutonLabel();

    MakeCurvedBtn(
        AutonScreen, "Prev", 28, 84, 130, 66,
        neutralBtn, lightBorder,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                SelectedAutonIndex--;
                RefreshAutonLabel();
            }
        }
    );

    MakeCurvedBtn(
        AutonScreen, "Next", 175, 84, 130, 66,
        accentOrange, lv_color_hex(0xFF9E44),
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                SelectedAutonIndex++;
                RefreshAutonLabel();
            }
        }
    );

    MakeCurvedBtn(
        AutonScreen, "Home", 322, 84, 130, 66,
        neutralBtn, lightBorder,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                OpenUiPage(ActiveUiPage::Home);
            }
        }
    );

    // --- Stats Placeholder Screen ---
    StatsScreen = lv_obj_create(nullptr);
    StyleScreenBg(StatsScreen, bgDark);

    lv_obj_t* statsPlaceholder = lv_label_create(StatsScreen);
    lv_obj_set_pos(statsPlaceholder, 24, 24);
    lv_obj_set_style_text_color(statsPlaceholder, lv_color_white(), LV_PART_MAIN);
    lv_label_set_text(statsPlaceholder, "Stats placeholder (D-Pad Right -> Home)");

    MakeCurvedBtn(
        StatsScreen, "Home", 28, 152, 135, 58,
        accentTeal, lv_palette_lighten(LV_PALETTE_TEAL, 1),
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                OpenUiPage(ActiveUiPage::Home);
            }
        }
    );
}   