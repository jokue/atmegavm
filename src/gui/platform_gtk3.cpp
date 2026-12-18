#include "spicboard_ui.h"

#include <gtk/gtk.h>
#include <gdk/gdkkeysyms.h>

#include <cctype>
#include <clocale>
#include <string>

namespace {

struct GtkGuiState {
    UiCallbacks *cb = nullptr;
    GtkWidget *window = nullptr;
    GtkWidget *area = nullptr;
    int width = 0;
    int height = 0;
    guint idle_id = 0;
    bool key_down[128]{};
};

int translate_keyval(guint keyval) {
    if (keyval == GDK_KEY_space) return ' ';
    if (keyval == GDK_KEY_BackSpace) return UiEvent::kKeyBackspace;
    if (keyval == GDK_KEY_Return || keyval == GDK_KEY_KP_Enter) return UiEvent::kKeyEnter;
    if (keyval == GDK_KEY_comma) return ',';
    if (keyval >= '0' && keyval <= '9') return static_cast<int>(keyval);
    if (keyval >= GDK_KEY_KP_0 && keyval <= GDK_KEY_KP_9) return '0' + static_cast<int>(keyval - GDK_KEY_KP_0);
    if (keyval >= 'a' && keyval <= 'z') return std::toupper(static_cast<int>(keyval));
    if (keyval >= 'A' && keyval <= 'Z') return static_cast<int>(keyval);
    return 0;
}

std::string gtk_open_bin_dialog(GtkWindow *parent) {
    GtkWidget *dialog = gtk_file_chooser_dialog_new(
        "Open AVR Firmware (.elf / .hex / .bin)",
        parent,
        GTK_FILE_CHOOSER_ACTION_OPEN,
        "_Cancel", GTK_RESPONSE_CANCEL,
        "_Open", GTK_RESPONSE_ACCEPT,
        nullptr);

    GtkFileFilter *bin_filter = gtk_file_filter_new();
    gtk_file_filter_set_name(bin_filter, "AVR Firmware (*.elf, *.hex, *.bin)");
    gtk_file_filter_add_pattern(bin_filter, "*.elf");
    gtk_file_filter_add_pattern(bin_filter, "*.hex");
    gtk_file_filter_add_pattern(bin_filter, "*.ihex");
    gtk_file_filter_add_pattern(bin_filter, "*.bin");
    gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(dialog), bin_filter);

    GtkFileFilter *all_filter = gtk_file_filter_new();
    gtk_file_filter_set_name(all_filter, "All Files");
    gtk_file_filter_add_pattern(all_filter, "*");
    gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(dialog), all_filter);

    std::string result;
    if (gtk_dialog_run(GTK_DIALOG(dialog)) == GTK_RESPONSE_ACCEPT) {
        char *fname = gtk_file_chooser_get_filename(GTK_FILE_CHOOSER(dialog));
        if (fname) {
            result = fname;
            g_free(fname);
        }
    }
    gtk_widget_destroy(dialog);
    return result;
}

std::string gtk_open_board_dialog(GtkWindow *parent) {
    GtkWidget *dialog = gtk_file_chooser_dialog_new(
        "Open Virtual Board Layout (.board / .json)",
        parent,
        GTK_FILE_CHOOSER_ACTION_OPEN,
        "_Cancel", GTK_RESPONSE_CANCEL,
        "_Open", GTK_RESPONSE_ACCEPT,
        nullptr);

    GtkFileFilter *board_filter = gtk_file_filter_new();
    gtk_file_filter_set_name(board_filter, "Board Layout (*.board, *.json)");
    gtk_file_filter_add_pattern(board_filter, "*.board");
    gtk_file_filter_add_pattern(board_filter, "*.json");
    gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(dialog), board_filter);

    GtkFileFilter *all_filter = gtk_file_filter_new();
    gtk_file_filter_set_name(all_filter, "All Files");
    gtk_file_filter_add_pattern(all_filter, "*");
    gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(dialog), all_filter);

    std::string result;
    if (gtk_dialog_run(GTK_DIALOG(dialog)) == GTK_RESPONSE_ACCEPT) {
        char *fname = gtk_file_chooser_get_filename(GTK_FILE_CHOOSER(dialog));
        if (fname) {
            result = fname;
            g_free(fname);
        }
    }
    gtk_widget_destroy(dialog);
    return result;
}

std::string gtk_save_vcd_dialog(GtkWindow *parent) {
    GtkWidget *dialog = gtk_file_chooser_dialog_new(
        "Save VCD Logic Trace (.vcd)",
        parent,
        GTK_FILE_CHOOSER_ACTION_SAVE,
        "_Cancel", GTK_RESPONSE_CANCEL,
        "_Save", GTK_RESPONSE_ACCEPT,
        nullptr);
    gtk_file_chooser_set_do_overwrite_confirmation(GTK_FILE_CHOOSER(dialog), TRUE);
    gtk_file_chooser_set_current_name(GTK_FILE_CHOOSER(dialog), "atmegavm_trace.vcd");

    GtkFileFilter *vcd_filter = gtk_file_filter_new();
    gtk_file_filter_set_name(vcd_filter, "VCD Trace (*.vcd)");
    gtk_file_filter_add_pattern(vcd_filter, "*.vcd");
    gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(dialog), vcd_filter);

    GtkFileFilter *all_filter = gtk_file_filter_new();
    gtk_file_filter_set_name(all_filter, "All Files");
    gtk_file_filter_add_pattern(all_filter, "*");
    gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(dialog), all_filter);

    std::string result;
    if (gtk_dialog_run(GTK_DIALOG(dialog)) == GTK_RESPONSE_ACCEPT) {
        char *fname = gtk_file_chooser_get_filename(GTK_FILE_CHOOSER(dialog));
        if (fname) {
            result = fname;
            g_free(fname);
        }
    }
    gtk_widget_destroy(dialog);
    return result;
}

void on_window_destroy(GtkWidget *, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st) {
        st->window = nullptr;
        st->area = nullptr;
    }
    gtk_main_quit();
}

gboolean on_draw(GtkWidget *, cairo_t *cr, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (!st || !st->cb || !st->cb->get_pixels) {
        return FALSE;
    }
    const uint32_t *px = st->cb->get_pixels();
    if (!px) {
        return FALSE;
    }

    // Little-endian x86-64 CAIRO_FORMAT_RGB24 matches 0x00RRGGBB natively
    cairo_surface_t *surf = cairo_image_surface_create_for_data(
        reinterpret_cast<unsigned char *>(const_cast<uint32_t *>(px)),
        CAIRO_FORMAT_RGB24,
        st->width,
        st->height,
        st->width * 4);
    cairo_set_source_surface(cr, surf, 0.0, 0.0);
    cairo_paint(cr);
    cairo_surface_destroy(surf);
    return FALSE;
}

gboolean on_button_press(GtkWidget *, GdkEventButton *ev, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st && st->cb && st->cb->on_event && ev->button == 1) {
        UiEvent uev{};
        uev.type = UiEvent::Type::MouseDown;
        uev.x = static_cast<int>(ev->x);
        uev.y = static_cast<int>(ev->y);
        st->cb->on_event(uev);
        gtk_widget_queue_draw(st->area);
    }
    return TRUE;
}

gboolean on_button_release(GtkWidget *, GdkEventButton *ev, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st && st->cb && st->cb->on_event && ev->button == 1) {
        UiEvent uev{};
        uev.type = UiEvent::Type::MouseUp;
        uev.x = static_cast<int>(ev->x);
        uev.y = static_cast<int>(ev->y);
        st->cb->on_event(uev);
        gtk_widget_queue_draw(st->area);
    }
    return TRUE;
}

gboolean on_motion(GtkWidget *, GdkEventMotion *ev, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st && st->cb && st->cb->on_event) {
        UiEvent uev{};
        uev.type = UiEvent::Type::MouseMove;
        uev.x = static_cast<int>(ev->x);
        uev.y = static_cast<int>(ev->y);
        st->cb->on_event(uev);
    }
    return TRUE;
}

gboolean on_key_press(GtkWidget *, GdkEventKey *ev, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (ev->keyval == GDK_KEY_Escape) {
        if (st && st->cb && st->cb->on_escape && st->cb->on_escape()) {
            if (st->area) gtk_widget_queue_draw(st->area);
            return TRUE;
        }
        if (st && st->window) {
            gtk_widget_destroy(st->window);
        } else {
            gtk_main_quit();
        }
        return TRUE;
    }
    if (st && st->cb && st->cb->on_event) {
        int key = translate_keyval(ev->keyval);
        if (key > 0 && key < 128) {
            if (st->key_down[key] && key != UiEvent::kKeyBackspace) {
                return TRUE; // Ignore X11/Wayland auto-repeat while key is held
            }
            st->key_down[key] = true;
            UiEvent uev{};
            uev.type = UiEvent::Type::KeyDown;
            uev.key = key;
            st->cb->on_event(uev);
            gtk_widget_queue_draw(st->area);
            return TRUE;
        }
    }
    return FALSE;
}

gboolean on_key_release(GtkWidget *, GdkEventKey *ev, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st && st->cb && st->cb->on_event) {
        int key = translate_keyval(ev->keyval);
        if (key > 0 && key < 128) {
            st->key_down[key] = false;
            UiEvent uev{};
            uev.type = UiEvent::Type::KeyUp;
            uev.key = key;
            st->cb->on_event(uev);
            gtk_widget_queue_draw(st->area);
            return TRUE;
        }
    }
    return FALSE;
}

gboolean on_focus_out(GtkWidget *, GdkEventFocus *, gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st && st->cb && st->cb->on_event) {
        bool any = false;
        for (int k = 0; k < 128; ++k) {
            if (st->key_down[k]) {
                st->key_down[k] = false;
                UiEvent uev{};
                uev.type = UiEvent::Type::KeyUp;
                uev.key = k;
                st->cb->on_event(uev);
                any = true;
            }
        }
        if (any) {
            gtk_widget_queue_draw(st->area);
        }
    }
    return FALSE;
}

gboolean on_idle_turbo(gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (!st || !st->cb || !st->cb->is_turbo_running || !st->cb->is_turbo_running()) {
        if (st) st->idle_id = 0;
        return G_SOURCE_REMOVE;
    }
    if (st->cb->on_tick) {
        st->cb->on_tick();
        if (!st->cb->consume_dirty || st->cb->consume_dirty()) {
            gtk_widget_queue_draw(st->area);
        }
    }
    return G_SOURCE_CONTINUE;
}

gboolean on_timer_tick(gpointer user_data) {
    auto *st = static_cast<GtkGuiState *>(user_data);
    if (st && st->cb) {
        bool turbo = st->cb->is_turbo_running && st->cb->is_turbo_running();
        if (turbo) {
            if (st->idle_id == 0) {
                st->idle_id = g_idle_add_full(G_PRIORITY_DEFAULT_IDLE, on_idle_turbo, st, nullptr);
            }
            return G_SOURCE_CONTINUE;
        }
        if (st->cb->on_tick) {
            st->cb->on_tick();
            if (!st->cb->consume_dirty || st->cb->consume_dirty()) {
                gtk_widget_queue_draw(st->area);
            }
        }
    }
    return G_SOURCE_CONTINUE;
}

} // namespace

int run_platform_gui(const char *title, int width, int height, UiCallbacks &cb) {
    int fake_argc = 0;
    char **fake_argv = nullptr;
    if (!gtk_init_check(&fake_argc, &fake_argv)) {
        fprintf(stderr, "atmegavm: could not initialize GTK3 display (pass --headless for CLI mode).\n");
        return 1;
    }
    // Keep '.' as decimal separator for snprintf/parsing regardless of system locale (e.g. de_DE)
    std::setlocale(LC_NUMERIC, "C");

    GtkGuiState st{};
    st.cb = &cb;
    st.width = width;
    st.height = height;

    st.window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(st.window), title ? title : "atmegavm");
    gtk_window_set_resizable(GTK_WINDOW(st.window), FALSE);
    gtk_window_set_position(GTK_WINDOW(st.window), GTK_WIN_POS_CENTER);

    st.area = gtk_drawing_area_new();
    gtk_widget_set_size_request(st.area, width, height);
    gtk_widget_add_events(
        st.area,
        GDK_BUTTON_PRESS_MASK | GDK_BUTTON_RELEASE_MASK | GDK_POINTER_MOTION_MASK);
    gtk_container_add(GTK_CONTAINER(st.window), st.area);

    g_signal_connect(st.window, "destroy", G_CALLBACK(on_window_destroy), &st);
    g_signal_connect(st.window, "key-press-event", G_CALLBACK(on_key_press), &st);
    g_signal_connect(st.window, "key-release-event", G_CALLBACK(on_key_release), &st);
    g_signal_connect(st.window, "focus-out-event", G_CALLBACK(on_focus_out), &st);
    g_signal_connect(st.area, "draw", G_CALLBACK(on_draw), &st);
    g_signal_connect(st.area, "button-press-event", G_CALLBACK(on_button_press), &st);
    g_signal_connect(st.area, "button-release-event", G_CALLBACK(on_button_release), &st);
    g_signal_connect(st.area, "motion-notify-event", G_CALLBACK(on_motion), &st);

    cb.request_open_file = [win = GTK_WINDOW(st.window)]() {
        return gtk_open_bin_dialog(win);
    };
    cb.request_open_board = [win = GTK_WINDOW(st.window)]() {
        return gtk_open_board_dialog(win);
    };
    cb.request_save_vcd = [win = GTK_WINDOW(st.window)]() {
        return gtk_save_vcd_dialog(win);
    };

    if (cb.on_tick) {
        cb.on_tick();
    }

    guint timer_id = g_timeout_add(16, on_timer_tick, &st);
    gtk_widget_show_all(st.window);
    gtk_main();

    if (timer_id != 0) {
        g_source_remove(timer_id);
    }
    if (st.idle_id != 0) {
        g_source_remove(st.idle_id);
    }
    cb.request_open_file = nullptr;
    cb.request_open_board = nullptr;
    cb.request_save_vcd = nullptr;
    if (st.window != nullptr) {
        gtk_widget_destroy(st.window);
    }
    return 0;
}
