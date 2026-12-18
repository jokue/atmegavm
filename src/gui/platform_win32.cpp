#include "spicboard_ui.h"
#include "../path_util.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>

#include <cstring>
#include <string>
#include <vector>

namespace {

struct Win32GuiState {
    UiCallbacks *cb = nullptr;
    int width = 0;
    int height = 0;
    BITMAPINFO bmi{};
    UINT_PTR timer_id = 0;
    bool key_down[128]{};
};

int translate_vk(WPARAM vk) {
    if (vk == VK_SPACE) return ' ';
    if (vk == VK_BACK) return UiEvent::kKeyBackspace;
    if (vk == VK_RETURN) return UiEvent::kKeyEnter;
    if (vk == VK_OEM_COMMA) return ',';
    if (vk >= '0' && vk <= '9') return static_cast<int>(vk);
    if (vk >= VK_NUMPAD0 && vk <= VK_NUMPAD9) return '0' + static_cast<int>(vk - VK_NUMPAD0);
    if (vk >= 'A' && vk <= 'Z') return static_cast<int>(vk);
    return 0;
}

std::string win32_open_dialog(HWND owner, const wchar_t *filter, const wchar_t *title) {
    ReleaseCapture();
    std::vector<wchar_t> filename(4096u, L'\0');
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = filename.data();
    ofn.nMaxFile = static_cast<DWORD>(filename.size());
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetOpenFileNameW(&ofn)) {
        return atmegavm::utf8_from_wide(filename.data());
    }
    return {};
}

std::string win32_open_bin_dialog(HWND owner) {
    return win32_open_dialog(
        owner,
        L"AVR Firmware (*.elf;*.hex;*.bin)\0*.elf;*.hex;*.bin\0All Files (*.*)\0*.*\0",
        L"Open AVR Firmware (.elf / .hex / .bin)");
}

std::string win32_open_board_dialog(HWND owner) {
    return win32_open_dialog(
        owner,
        L"Board Layout (*.board;*.json)\0*.board;*.json\0All Files (*.*)\0*.*\0",
        L"Open Virtual Board Layout (.board / .json)");
}

std::string win32_save_vcd_dialog(HWND owner) {
    ReleaseCapture();
    std::vector<wchar_t> filename(4096u, L'\0');
    static constexpr wchar_t kDefName[] = L"atmegavm_trace.vcd";
    std::memcpy(filename.data(), kDefName, sizeof(kDefName));
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = L"VCD Trace (*.vcd)\0*.vcd\0All Files (*.*)\0*.*\0";
    ofn.lpstrFile = filename.data();
    ofn.nMaxFile = static_cast<DWORD>(filename.size());
    ofn.lpstrDefExt = L"vcd";
    ofn.lpstrTitle = L"Save VCD Logic Trace (.vcd)";
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetSaveFileNameW(&ofn)) {
        return atmegavm::utf8_from_wide(filename.data());
    }
    return {};
}

LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    auto *st = reinterpret_cast<Win32GuiState *>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));

    switch (msg) {
        case WM_ERASEBKGND:
            return 1; // Framebuffer repaints entire client area -> no flicker

        case WM_PAINT: {
            PAINTSTRUCT ps{};
            HDC hdc = BeginPaint(hwnd, &ps);
            if (st && st->cb && st->cb->get_pixels) {
                const uint32_t *px = st->cb->get_pixels();
                if (px) {
                    StretchDIBits(
                        hdc,
                        0, 0, st->width, st->height,
                        0, 0, st->width, st->height,
                        px, &st->bmi, DIB_RGB_COLORS, SRCCOPY);
                }
            }
            EndPaint(hwnd, &ps);
            return 0;
        }

        case WM_TIMER:
            if (st && st->cb && st->cb->on_tick &&
                !(st->cb->is_turbo_running && st->cb->is_turbo_running())) {
                st->cb->on_tick();
                if (!st->cb->consume_dirty || st->cb->consume_dirty()) {
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;

        case WM_LBUTTONDOWN:
            if (st && st->cb && st->cb->on_event) {
                SetCapture(hwnd);
                UiEvent ev{};
                ev.type = UiEvent::Type::MouseDown;
                ev.x = GET_X_LPARAM(lp);
                ev.y = GET_Y_LPARAM(lp);
                st->cb->on_event(ev);
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;

        case WM_LBUTTONUP:
            if (st && st->cb && st->cb->on_event) {
                ReleaseCapture();
                UiEvent ev{};
                ev.type = UiEvent::Type::MouseUp;
                ev.x = GET_X_LPARAM(lp);
                ev.y = GET_Y_LPARAM(lp);
                st->cb->on_event(ev);
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;

        case WM_MOUSEMOVE:
            if (st && st->cb && st->cb->on_event) {
                UiEvent ev{};
                ev.type = UiEvent::Type::MouseMove;
                ev.x = GET_X_LPARAM(lp);
                ev.y = GET_Y_LPARAM(lp);
                st->cb->on_event(ev);
            }
            return 0;

        case WM_KEYDOWN:
            if (st && st->cb && st->cb->on_event) {
                const bool is_repeat = (lp & 0x40000000L) != 0;
                if (wp == VK_ESCAPE && !is_repeat) {
                    if (st->cb->on_escape && st->cb->on_escape()) {
                        InvalidateRect(hwnd, nullptr, FALSE);
                        return 0;
                    }
                    DestroyWindow(hwnd);
                    return 0;
                }
                int key = translate_vk(wp);
                if (key > 0 && key < 128 && (!is_repeat || key == UiEvent::kKeyBackspace)) {
                    st->key_down[key] = true;
                    UiEvent ev{};
                    ev.type = UiEvent::Type::KeyDown;
                    ev.key = key;
                    st->cb->on_event(ev);
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;

        case WM_KEYUP:
            if (st && st->cb && st->cb->on_event) {
                int key = translate_vk(wp);
                if (key > 0 && key < 128) {
                    st->key_down[key] = false;
                    UiEvent ev{};
                    ev.type = UiEvent::Type::KeyUp;
                    ev.key = key;
                    st->cb->on_event(ev);
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;

        case WM_KILLFOCUS:
            if (st && st->cb && st->cb->on_event) {
                bool any = false;
                for (int k = 0; k < 128; ++k) {
                    if (st->key_down[k]) {
                        st->key_down[k] = false;
                        UiEvent ev{};
                        ev.type = UiEvent::Type::KeyUp;
                        ev.key = k;
                        st->cb->on_event(ev);
                        any = true;
                    }
                }
                if (any) {
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;

        case WM_DESTROY:
            if (st && st->timer_id != 0) {
                KillTimer(hwnd, st->timer_id);
                st->timer_id = 0;
            }
            SetWindowLongPtrA(hwnd, GWLP_USERDATA, 0);
            PostQuitMessage(0);
            return 0;

        default:
            return DefWindowProcA(hwnd, msg, wp, lp);
    }
}

} // namespace

int run_platform_gui(const char *title, int width, int height, UiCallbacks &cb) {
    HINSTANCE hinst = GetModuleHandleA(nullptr);
    const char *kClassName = "AtmegavmSpicboardWindowClass";

    WNDCLASSEXA wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = hinst;
    wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
    wc.lpszClassName = kClassName;
    RegisterClassExA(&wc);

    DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT rc{0, 0, width, height};
    AdjustWindowRect(&rc, style, FALSE);
    int win_w = rc.right - rc.left;
    int win_h = rc.bottom - rc.top;

    int screen_w = GetSystemMetrics(SM_CXSCREEN);
    int screen_h = GetSystemMetrics(SM_CYSCREEN);
    int pos_x = (screen_w > win_w) ? (screen_w - win_w) / 2 : CW_USEDEFAULT;
    int pos_y = (screen_h > win_h) ? (screen_h - win_h) / 2 : CW_USEDEFAULT;

    HWND hwnd = CreateWindowExA(
        0, kClassName, title ? title : "atmegavm", style,
        pos_x, pos_y, win_w, win_h,
        nullptr, nullptr, hinst, nullptr);
    if (!hwnd) {
        UnregisterClassA(kClassName, hinst);
        return 1;
    }

    Win32GuiState state{};
    state.cb = &cb;
    state.width = width;
    state.height = height;
    state.bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    state.bmi.bmiHeader.biWidth = width;
    state.bmi.bmiHeader.biHeight = -height; // Top-down DIB matching 0x00RRGGBB framebuffer
    state.bmi.bmiHeader.biPlanes = 1;
    state.bmi.bmiHeader.biBitCount = 32;
    state.bmi.bmiHeader.biCompression = BI_RGB;

    cb.request_open_file  = [hwnd]() { return win32_open_bin_dialog(hwnd); };
    cb.request_open_board = [hwnd]() { return win32_open_board_dialog(hwnd); };
    cb.request_save_vcd   = [hwnd]() { return win32_save_vcd_dialog(hwnd); };

    SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(&state));
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    if (cb.on_tick) {
        cb.on_tick();
        InvalidateRect(hwnd, nullptr, FALSE);
    }

    state.timer_id = SetTimer(hwnd, 1, 16, nullptr);

    MSG msg{};
    bool quit = false;
    while (!quit) {
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                quit = true;
                break;
            }
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        if (quit) break;

        if (cb.is_turbo_running && cb.is_turbo_running()) {
            if (cb.on_tick) {
                cb.on_tick();
            }
            if (!cb.consume_dirty || cb.consume_dirty()) {
                InvalidateRect(hwnd, nullptr, FALSE);
                UpdateWindow(hwnd);
            }
        } else {
            BOOL r = GetMessageA(&msg, nullptr, 0, 0);
            if (r <= 0) break;
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
    }

    cb.request_open_file  = nullptr;
    cb.request_open_board = nullptr;
    cb.request_save_vcd   = nullptr;
    if (IsWindow(hwnd)) {
        SetWindowLongPtrA(hwnd, GWLP_USERDATA, 0);
        DestroyWindow(hwnd);
    }
    UnregisterClassA(kClassName, hinst);
    return 0;
}
