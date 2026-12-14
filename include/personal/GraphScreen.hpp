#pragma once
#include "main.h"
#include "liblvgl/lvgl.h"
#include "liblvgl/core/lv_obj.h"
#include "liblvgl/core/lv_obj_pos.h"
#include "liblvgl/core/lv_obj_style.h"
#include "liblvgl/display/lv_display.h"
#include "liblvgl/misc/lv_event.h"
#include "liblvgl/misc/lv_palette.h"
#include "liblvgl/misc/lv_types.h"
#include "liblvgl/widgets/button/lv_button.h"
#include "liblvgl/widgets/chart/lv_chart.h"
#include "liblvgl/widgets/label/lv_label.h"
#include "pros/rtos.hpp"
#include <cstddef>
#include <cstdint>

//graph screen variables    
inline bool ShowGraphScreen = false;
inline int GraphYMin = 0;
inline int GraphYMax = 100;
inline int GraphTargetValue = 75;

inline constexpr uint32_t GRAPH_TICK_MS = 100; // 0.1s per sample
inline constexpr uint16_t GRAPH_POINTS = 100;  // 10.0s window

inline lv_obj_t * GraphScreen = nullptr;
inline lv_obj_t * GraphReturnScreen = nullptr; // Pass `Home` in CreateGraphScreen(Home)
inline lv_obj_t * GraphChart = nullptr;
inline lv_chart_series_t * LiveSeries = nullptr;
inline lv_chart_series_t * TargetSeries = nullptr;
inline lv_obj_t * GraphStatusLabel = nullptr;

inline bool lastShowGraphScreen = false;
inline int lastGraphYMax = -999999;
inline int lastGraphYMin = -999999;
inline int lastGraphTarget = -999999;
inline uint32_t graphTicksElapsed = 0;

inline void UpdateGraphConfig() {
    if (!GraphChart || !LiveSeries || !TargetSeries) return;

    lv_chart_set_range(GraphChart, LV_CHART_AXIS_PRIMARY_Y, GraphYMin, GraphYMax);

    for (uint16_t i = 0; i < GRAPH_POINTS; i++) {
        lv_chart_set_value_by_id(GraphChart, TargetSeries, i, GraphTargetValue);
    }

    lv_chart_refresh(GraphChart);
}

inline void PushGraphValue(int val) {
    if (!GraphChart || !LiveSeries || !TargetSeries) return;

    if (GraphYMax != lastGraphYMax || GraphYMin != lastGraphYMin || GraphTargetValue != lastGraphTarget) {
        lastGraphYMax = GraphYMax;
        lastGraphYMin = GraphYMin;
        lastGraphTarget = GraphTargetValue;
        UpdateGraphConfig();
    }

    graphTicksElapsed++;
    float elapsedSec = graphTicksElapsed * 0.1f;

    lv_chart_set_next_value(GraphChart, LiveSeries, val);
    lv_chart_set_next_value(GraphChart, TargetSeries, GraphTargetValue);
    lv_chart_refresh(GraphChart);

    if (GraphStatusLabel) {
        lv_label_set_text_fmt(GraphStatusLabel,
            "Val: %d | Tgt: %d | YMax: %d | t: %.1fs (0.1s/pt)",
            val, GraphTargetValue, GraphYMax, elapsedSec);
    }
}

inline void PlotGraphArray(const int* data, size_t len) {
    if (!GraphChart || !LiveSeries || !TargetSeries || !data) return;
    for (size_t i = 0; i < len; i++) {
        PushGraphValue(data[i]);
        pros::delay(GRAPH_TICK_MS);
    }
}

inline void SyncGraphScreenToggle() {
    if (ShowGraphScreen == lastShowGraphScreen) return;
    lastShowGraphScreen = ShowGraphScreen;

    if (ShowGraphScreen && GraphScreen) {
        lv_screen_load(GraphScreen);
    } else if (!ShowGraphScreen && GraphReturnScreen) {
        lv_screen_load(GraphReturnScreen);
    }
}

inline lv_obj_t* MakeGraphBtn(lv_obj_t* parent, const char* text, int x, int y, int w, int h, lv_event_cb_t cb) {
    lv_obj_t* btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    if (cb) lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, nullptr);
    lv_obj_t* lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_center(lbl);
    return btn;
}

inline void CreateGraphScreen(lv_obj_t* returnScreen = nullptr) {
    GraphReturnScreen = returnScreen;

    GraphScreen = lv_obj_create(nullptr);

    // DEBUG: make whole screen blue
    lv_obj_set_style_bg_color(
        GraphScreen,
        lv_palette_main(LV_PALETTE_BLUE),
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_opa(
        GraphScreen,
        LV_OPA_COVER,
        LV_PART_MAIN
    );

    GraphStatusLabel = lv_label_create(GraphScreen);
    lv_obj_set_pos(GraphStatusLabel, 12, 10);
    lv_label_set_text(GraphStatusLabel,
        "Val: -- | Tgt: 75 | YMax: 100 | t: 0.0s");

    GraphChart = lv_chart_create(GraphScreen);
    lv_obj_set_size(GraphChart, 330, 175);
    lv_obj_set_pos(GraphChart, 135, 38);

    // DEBUG: make chart red
    lv_obj_set_style_bg_color(
        GraphChart,
        lv_palette_main(LV_PALETTE_RED),
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_opa(
        GraphChart,
        LV_OPA_COVER,
        LV_PART_MAIN
    );

    lv_chart_set_type(GraphChart, LV_CHART_TYPE_LINE);
    lv_chart_set_update_mode(GraphChart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_point_count(GraphChart, GRAPH_POINTS);
    lv_chart_set_div_line_count(GraphChart, 5, 10);

    // REMOVE THIS FOR NOW
    // lv_obj_set_style_size(GraphChart, 0, 0, LV_PART_INDICATOR);

    LiveSeries = lv_chart_add_series(
        GraphChart,
        lv_palette_main(LV_PALETTE_ORANGE),
        LV_CHART_AXIS_PRIMARY_Y
    );

    TargetSeries = lv_chart_add_series(
        GraphChart,
        lv_palette_main(LV_PALETTE_TEAL),
        LV_CHART_AXIS_PRIMARY_Y
    );

    MakeGraphBtn(GraphScreen, "-Tgt", 10, 42, 55, 36,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED)
                GraphTargetValue -= 5;
        });

    MakeGraphBtn(GraphScreen, "+Tgt", 70, 42, 55, 36,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED)
                GraphTargetValue += 5;
        });

    MakeGraphBtn(GraphScreen, "-YMax", 10, 88, 55, 36,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED)
                GraphYMax -= 10;
        });

    MakeGraphBtn(GraphScreen, "+YMax", 70, 88, 55, 36,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED)
                GraphYMax += 10;
        });

    MakeGraphBtn(GraphScreen, "Back", 10, 185, 115, 45,
        [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                ShowGraphScreen = false;
                if (GraphReturnScreen)
                    lv_screen_load(GraphReturnScreen);
            }
        });

    UpdateGraphConfig();
}