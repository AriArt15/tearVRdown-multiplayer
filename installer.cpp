#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif

#include <windows.h>
#include <commctrl.h>
#include <shobjidl.h>
#include <shellapi.h>
#include <tlhelp32.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

constexpr wchar_t kWindowClass[] = L"tearVRdownInstallerWnd";
constexpr wchar_t kAppId[]       = L"1167630";

constexpr int kIdPathEdit    = 101;
constexpr int kIdBrowseBtn   = 102;
constexpr int kIdAutoBtn     = 103;
constexpr int kIdStatusLbl   = 104;
constexpr int kIdInstallBtn  = 105;
constexpr int kIdRemoveBtn   = 106;
constexpr int kIdOpenDirBtn  = 107;
constexpr int kIdLogEdit     = 108;
constexpr int kIdTitleLbl    = 109;
constexpr int kIdPathLbl     = 110;

struct Strings {
    const wchar_t* winTitle;
    const wchar_t* header;
    const wchar_t* pathLabel;
    const wchar_t* browseBtn;
    const wchar_t* findBtn;
    const wchar_t* installBtn;
    const wchar_t* removeBtn;
    const wchar_t* openDirBtn;
    const wchar_t* browseTitle;
    const wchar_t* logPayloadOk;
    const wchar_t* logPayloadErr;
    const wchar_t* logFound;
    const wchar_t* logNotFound;
    const wchar_t* logPicked;
    const wchar_t* statusNoPayload;
    const wchar_t* statusNotFound;
    const wchar_t* statusInvalid;
    const wchar_t* statusInstalled;
    const wchar_t* statusUpgrade;
    const wchar_t* statusDowngrade;
    const wchar_t* statusReady;
    const wchar_t* oldVerName;
    const wchar_t* askDowngrade;
    const wchar_t* logCancelDowngrade;
    const wchar_t* errBadDir;
    const wchar_t* errNoPayload;
    const wchar_t* warnRunningInstall;
    const wchar_t* logCancelRunning;
    const wchar_t* logBackup;
    const wchar_t* errMkdir;
    const wchar_t* errCopyDll;
    const wchar_t* errCopyReproj;
    const wchar_t* errCopyHands;
    const wchar_t* logInstalled;
    const wchar_t* msgInstalled;
    const wchar_t* warnRunningRemove;
    const wchar_t* logCancelRemove;
    const wchar_t* askRemove;
    const wchar_t* errDelete;
    const wchar_t* logRestored;
    const wchar_t* logRemoved;
    const wchar_t* msgRemoved;
    const wchar_t* askElevate;
};

constexpr Strings kStrRu = {
    L"tearVRdown - Установщик",
    L"Автоустановка tearVRdown (dxgi.dll + shaders)",
    L"Папка с игрой Teardown (где находится teardown.exe):",
    L"Обзор...",
    L"Найти",
    L"Установить VR",
    L"Удалить VR",
    L"Открыть папку игры",
    L"Выберите папку с teardown.exe",
    L"[OK] Файлы найдены: dxgi.dll + shaders\\*.hlsl",
    L"[ERR] Рядом не найдена папка files с dxgi.dll и shaders.",
    L"[OK] Найдена папка Teardown: ",
    L"[!] Не удалось найти Teardown. Выберите папку вручную.",
    L"[i] Выбрана папка: ",
    L"Ошибка: рядом не найдена папка files (dxgi.dll и shaders).",
    L"Папка Teardown не найдена. Выберите её кнопкой «Обзор...».",
    L"В выбранной папке нет teardown.exe.",
    L"Статус: уже установлена актуальная версия ",
    L"Статус: найдена старая версия %s, можно обновить до %s.",
    L"Статус: установлена более новая версия %s (в архиве %s).",
    L"Статус: игра найдена, готово к установке ",
    L"без версии",
    L"В папке игры уже установлена более новая версия (%s).\nАрхив содержит старую версию (%s).\n\nТочно перезаписать более новую версию старой?",
    L"[!] Откат версии отменён пользователем.",
    L"Укажите корректную папку Teardown (где лежит teardown.exe).",
    L"Не найдены файлы установки рядом с программой (папка files).",
    L"Игра Teardown сейчас запущена.\nЗакройте её и нажмите «Установить VR» снова.",
    L"[!] Установка отменена: teardown.exe запущен.",
    L"[i] Найден сторонний dxgi.dll, сохранён в dxgi.dll.tdvr_bak.",
    L"[ERR] Не удалось создать папку shaders: ",
    L"[ERR] Ошибка копирования dxgi.dll (код ",
    L"[ERR] Ошибка копирования depth_reproject.hlsl (код ",
    L"[ERR] Ошибка копирования stereo_hands.hlsl (код ",
    L"[OK] Скопированы dxgi.dll и shaders\\*.hlsl в:",
    L"tearVRdown установлен.\n\n"
    L"1. Подпишитесь на tearVRdown-multiplayer в Steam Workshop и включите мод.\n"
    L"2. Запустите OpenXR (SteamVR / Meta Link / Virtual Desktop).\n"
    L"3. Запустите Teardown.",
    L"Закройте Teardown перед удалением VR.",
    L"[!] Удаление отменено: teardown.exe запущен.",
    L"Удалить файлы tearVRdown (dxgi.dll и шейдеры) из папки игры?\nИгру и мод из Steam Workshop это не затронет.",
    L"[ERR] Не удалось удалить ",
    L"[i] Восстановлен исходный dxgi.dll из dxgi.dll.tdvr_bak.",
    L"[OK] Файлы tearVRdown удалены.",
    L"Файлы tearVRdown удалены.",
    L"Недостаточно прав для записи в папку игры.\nПерезапустить установщик от имени администратора?",
};

constexpr Strings kStrEn = {
    L"tearVRdown Installer",
    L"tearVRdown Auto-Installer (dxgi.dll + shaders)",
    L"Teardown game folder (containing teardown.exe):",
    L"Browse...",
    L"Find",
    L"Install VR",
    L"Remove VR",
    L"Open game folder",
    L"Select the folder containing teardown.exe",
    L"[OK] Payload found: dxgi.dll + shaders\\*.hlsl",
    L"[ERR] Folder 'files' with dxgi.dll and shaders was not found.",
    L"[OK] Found Teardown folder: ",
    L"[!] Could not find Teardown automatically. Browse manually.",
    L"[i] Selected folder: ",
    L"Error: folder 'files' (dxgi.dll and shaders) not found.",
    L"Teardown folder not found. Click Browse to select it.",
    L"Selected folder does not contain teardown.exe.",
    L"Status: up to date, installed version ",
    L"Status: older version %s found, can update to %s.",
    L"Status: newer version %s is installed (archive has %s).",
    L"Status: game found, ready to install ",
    L"unversioned",
    L"A newer version (%s) is already installed.\nThis archive contains an older version (%s).\n\nOverwrite with the older version anyway?",
    L"[!] Downgrade canceled by user.",
    L"Please select a valid Teardown folder (containing teardown.exe).",
    L"Installer payload not found next to the executable ('files' folder).",
    L"Teardown is currently running.\nClose it and click Install VR again.",
    L"[!] Install canceled: teardown.exe is running.",
    L"[i] Found existing dxgi.dll, backed up to dxgi.dll.tdvr_bak.",
    L"[ERR] Failed to create shaders folder: ",
    L"[ERR] Failed to copy dxgi.dll (error ",
    L"[ERR] Failed to copy depth_reproject.hlsl (error ",
    L"[ERR] Failed to copy stereo_hands.hlsl (error ",
    L"[OK] Copied dxgi.dll and shaders\\*.hlsl to:",
    L"tearVRdown installed.\n\n"
    L"1. Subscribe to tearVRdown-multiplayer on Steam Workshop and enable it.\n"
    L"2. Start your OpenXR runtime (SteamVR / Meta Link / Virtual Desktop).\n"
    L"3. Launch Teardown.",
    L"Close Teardown before removing VR.",
    L"[!] Removal canceled: teardown.exe is running.",
    L"Remove tearVRdown files (dxgi.dll and shaders) from the game folder?\nThis does not touch the game or the Workshop mod.",
    L"[ERR] Failed to delete ",
    L"[i] Restored previous dxgi.dll from dxgi.dll.tdvr_bak.",
    L"[OK] tearVRdown files removed.",
    L"tearVRdown files removed.",
    L"Access denied writing to the game folder.\nRestart installer as Administrator?",
};

struct AppState {
    HWND hwnd = nullptr;
    HWND titleLbl = nullptr;
    HWND pathLbl = nullptr;
    HWND pathEdit = nullptr;
    HWND browseBtn = nullptr;
    HWND autoBtn = nullptr;
    HWND statusLbl = nullptr;
    HWND installBtn = nullptr;
    HWND removeBtn = nullptr;
    HWND openDirBtn = nullptr;
    HWND logEdit = nullptr;
    HFONT fontUi = nullptr;
    HFONT fontBold = nullptr;
    HFONT fontMono = nullptr;
    fs::path exeDir;
    bool isRu = false;
};

AppState g_app;

const Strings& Tr() {
    return g_app.isRu ? kStrRu : kStrEn;
}

bool DetectSystemRussian() {
    LANGID lang = GetUserDefaultUILanguage();
    return PRIMARYLANGID(lang) == LANG_RUSSIAN;
}

struct PayloadPaths {
    fs::path dll;
    fs::path reprojectShader;
    fs::path handsShader;
    bool valid = false;
};

std::wstring TrimWs(const std::wstring& s) {
    size_t start = 0;
    while (start < s.size() && (s[start] == L' ' || s[start] == L'\t' || s[start] == L'\r' || s[start] == L'\n')) {
        ++start;
    }
    size_t end = s.size();
    while (end > start && (s[end - 1] == L' ' || s[end - 1] == L'\t' || s[end - 1] == L'\r' || s[end - 1] == L'\n')) {
        --end;
    }
    return s.substr(start, end - start);
}

std::wstring Utf8ToWide(const std::string& utf8) {
    if (utf8.empty()) return {};
    int needed = MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()), nullptr, 0);
    if (needed <= 0) return {};
    std::wstring out(static_cast<size_t>(needed), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()), out.data(), needed);
    return out;
}

std::string WideToUtf8(const std::wstring& wide) {
    if (wide.empty()) return {};
    int needed = WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), nullptr, 0, nullptr, nullptr);
    if (needed <= 0) return {};
    std::string out(static_cast<size_t>(needed), '\0');
    WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), out.data(), needed, nullptr, nullptr);
    return out;
}

std::wstring UnescapeVdf(const std::wstring& raw) {
    std::wstring out;
    out.reserve(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        if (raw[i] == L'\\' && i + 1 < raw.size()) {
            const wchar_t n = raw[i + 1];
            if (n == L'\\' || n == L'"') {
                out.push_back(n);
                ++i;
                continue;
            }
        }
        out.push_back(raw[i]);
    }
    return out;
}

std::wstring NormalizePathStr(const fs::path& p) {
    std::error_code ec;
    fs::path norm = fs::weakly_canonical(p, ec);
    if (ec) norm = p.lexically_normal();
    return norm.wstring();
}

std::wstring ReadTextFileUtf8(const fs::path& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    std::string bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (bytes.size() >= 3 &&
        static_cast<unsigned char>(bytes[0]) == 0xEF &&
        static_cast<unsigned char>(bytes[1]) == 0xBB &&
        static_cast<unsigned char>(bytes[2]) == 0xBF) {
        bytes.erase(0, 3);
    }
    return Utf8ToWide(bytes);
}

std::vector<std::wstring> ExtractQuotedTokens(const std::wstring& line) {
    std::vector<std::wstring> tokens;
    size_t i = 0;
    while (i < line.size()) {
        if (line[i] == L'"') {
            ++i;
            std::wstring tok;
            while (i < line.size()) {
                if (line[i] == L'\\' && i + 1 < line.size()) {
                    tok.push_back(line[i]);
                    tok.push_back(line[i + 1]);
                    i += 2;
                    continue;
                }
                if (line[i] == L'"') {
                    ++i;
                    break;
                }
                tok.push_back(line[i]);
                ++i;
            }
            tokens.push_back(UnescapeVdf(tok));
        } else {
            ++i;
        }
    }
    return tokens;
}

std::wstring ReadRegString(HKEY root, const wchar_t* subKey, const wchar_t* valueName) {
    HKEY hKey = nullptr;
    if (RegOpenKeyExW(root, subKey, 0, KEY_READ, &hKey) != ERROR_SUCCESS) {
        return {};
    }
    DWORD type = 0;
    DWORD size = 0;
    std::wstring result;
    if (RegQueryValueExW(hKey, valueName, nullptr, &type, nullptr, &size) == ERROR_SUCCESS &&
        (type == REG_SZ || type == REG_EXPAND_SZ) && size >= sizeof(wchar_t)) {
        result.resize(size / sizeof(wchar_t));
        if (RegQueryValueExW(hKey, valueName, nullptr, &type,
                             reinterpret_cast<LPBYTE>(result.data()), &size) == ERROR_SUCCESS) {
            while (!result.empty() && result.back() == L'\0') {
                result.pop_back();
            }
        } else {
            result.clear();
        }
    }
    RegCloseKey(hKey);
    return result;
}

bool IsValidTeardownDir(const fs::path& dir) {
    if (dir.empty()) return false;
    std::error_code ec;
    return fs::is_directory(dir, ec) && fs::is_regular_file(dir / L"teardown.exe", ec);
}

bool IsVrInstalled(const fs::path& dir) {
    if (!IsValidTeardownDir(dir)) return false;
    std::error_code ec;
    return fs::is_regular_file(dir / L"dxgi.dll", ec) &&
           fs::is_regular_file(dir / L"shaders" / L"depth_reproject.hlsl", ec) &&
           fs::is_regular_file(dir / L"shaders" / L"stereo_hands.hlsl", ec);
}

bool IsTeardownRunning() {
    HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (snap == INVALID_HANDLE_VALUE) return false;
    PROCESSENTRY32W pe{};
    pe.dwSize = sizeof(pe);
    bool running = false;
    if (Process32FirstW(snap, &pe)) {
        do {
            if (_wcsicmp(pe.szExeFile, L"teardown.exe") == 0) {
                running = true;
                break;
            }
        } while (Process32NextW(snap, &pe));
    }
    CloseHandle(snap);
    return running;
}

fs::path GetExeDir() {
    std::wstring buf(MAX_PATH, L'\0');
    for (;;) {
        DWORD len = GetModuleFileNameW(nullptr, buf.data(), static_cast<DWORD>(buf.size()));
        if (len == 0) return fs::current_path();
        if (len < buf.size() - 1) {
            buf.resize(len);
            return fs::path(buf).parent_path();
        }
        buf.resize(buf.size() * 2);
    }
}

PayloadPaths LocatePayload(const fs::path& exeDir) {
    std::error_code ec;
    const fs::path bases[] = {
        exeDir / L"files",
        exeDir,
    };
    for (const auto& base : bases) {
        PayloadPaths p;
        p.dll = base / L"dxgi.dll";
        p.reprojectShader = base / L"shaders" / L"depth_reproject.hlsl";
        p.handsShader = base / L"shaders" / L"stereo_hands.hlsl";
        if (fs::is_regular_file(p.dll, ec) &&
            fs::is_regular_file(p.reprojectShader, ec) &&
            fs::is_regular_file(p.handsShader, ec)) {
            p.valid = true;
            return p;
        }
    }
    return {};
}

void AddUniquePath(std::vector<fs::path>& list, const fs::path& p) {
    if (p.empty()) return;
    std::wstring norm = NormalizePathStr(p);
    for (const auto& existing : list) {
        if (_wcsicmp(NormalizePathStr(existing).c_str(), norm.c_str()) == 0) {
            return;
        }
    }
    list.push_back(p);
}

std::wstring ParseInstallDirFromManifest(const fs::path& acfPath) {
    const std::wstring content = ReadTextFileUtf8(acfPath);
    if (content.empty()) return {};
    size_t pos = 0;
    while (pos < content.size()) {
        size_t nl = content.find(L'\n', pos);
        std::wstring line = (nl == std::wstring::npos) ? content.substr(pos) : content.substr(pos, nl - pos);
        auto toks = ExtractQuotedTokens(line);
        if (toks.size() >= 2 && _wcsicmp(toks[0].c_str(), L"installdir") == 0) {
            return toks[1];
        }
        if (nl == std::wstring::npos) break;
        pos = nl + 1;
    }
    return {};
}

void ParseSteamLibraries(const fs::path& steamRoot, std::vector<fs::path>& outLibs) {
    AddUniquePath(outLibs, steamRoot);
    const fs::path vdfPath = steamRoot / L"steamapps" / L"libraryfolders.vdf";
    std::error_code ec;
    if (!fs::is_regular_file(vdfPath, ec)) return;

    const std::wstring content = ReadTextFileUtf8(vdfPath);
    size_t pos = 0;
    while (pos < content.size()) {
        size_t nl = content.find(L'\n', pos);
        std::wstring line = (nl == std::wstring::npos) ? content.substr(pos) : content.substr(pos, nl - pos);
        auto toks = ExtractQuotedTokens(line);
        if (toks.size() >= 2) {
            if (_wcsicmp(toks[0].c_str(), L"path") == 0) {
                AddUniquePath(outLibs, fs::path(toks[1]));
            } else {
                bool isDigits = !toks[0].empty();
                for (wchar_t ch : toks[0]) {
                    if (ch < L'0' || ch > L'9') { isDigits = false; break; }
                }
                if (isDigits && toks[1].find(L':') != std::wstring::npos) {
                    AddUniquePath(outLibs, fs::path(toks[1]));
                }
            }
        }
        if (nl == std::wstring::npos) break;
        pos = nl + 1;
    }
}

fs::path AutoFindTeardownDir() {
    std::vector<fs::path> candidates;
    AddUniquePath(candidates, g_app.exeDir);

    const std::wstring uninstallLoc = ReadRegString(
        HKEY_LOCAL_MACHINE,
        L"SOFTWARE\\Microsoft\\Windows\\CurrentVersion\\Uninstall\\Steam App 1167630",
        L"InstallLocation");
    if (!uninstallLoc.empty()) {
        AddUniquePath(candidates, fs::path(uninstallLoc));
    }

    std::vector<fs::path> steamRoots;
    const std::wstring r1 = ReadRegString(HKEY_CURRENT_USER, L"Software\\Valve\\Steam", L"SteamPath");
    const std::wstring r2 = ReadRegString(HKEY_LOCAL_MACHINE, L"SOFTWARE\\WOW6432Node\\Valve\\Steam", L"InstallPath");
    const std::wstring r3 = ReadRegString(HKEY_LOCAL_MACHINE, L"SOFTWARE\\Valve\\Steam", L"InstallPath");
    if (!r1.empty()) AddUniquePath(steamRoots, fs::path(r1));
    if (!r2.empty()) AddUniquePath(steamRoots, fs::path(r2));
    if (!r3.empty()) AddUniquePath(steamRoots, fs::path(r3));

    std::vector<fs::path> libraries;
    for (const auto& root : steamRoots) {
        ParseSteamLibraries(root, libraries);
    }

    for (const auto& lib : libraries) {
        const fs::path manifest = lib / L"steamapps" / (std::wstring(L"appmanifest_") + kAppId + L".acf");
        std::error_code ec;
        if (fs::is_regular_file(manifest, ec)) {
            const std::wstring installDir = ParseInstallDirFromManifest(manifest);
            if (!installDir.empty()) {
                AddUniquePath(candidates, lib / L"steamapps" / L"common" / installDir);
            }
        }
        AddUniquePath(candidates, lib / L"steamapps" / L"common" / L"Teardown");
    }

    const DWORD drives = GetLogicalDrives();
    for (int d = 0; d < 26; ++d) {
        if ((drives & (1u << d)) == 0) continue;
        wchar_t root[] = { static_cast<wchar_t>(L'A' + d), L':', L'\\', L'\0' };
        if (GetDriveTypeW(root) != DRIVE_FIXED) continue;
        fs::path dp(root);
        AddUniquePath(candidates, dp / L"SteamLibrary" / L"steamapps" / L"common" / L"Teardown");
        AddUniquePath(candidates, dp / L"Steam" / L"steamapps" / L"common" / L"Teardown");
        AddUniquePath(candidates, dp / L"Program Files (x86)" / L"Steam" / L"steamapps" / L"common" / L"Teardown");
        AddUniquePath(candidates, dp / L"Program Files" / L"Steam" / L"steamapps" / L"common" / L"Teardown");
        AddUniquePath(candidates, dp / L"Games" / L"Teardown");
        AddUniquePath(candidates, dp / L"Teardown");
    }

    for (const auto& c : candidates) {
        if (IsValidTeardownDir(c)) {
            std::error_code ec;
            fs::path canon = fs::weakly_canonical(c, ec);
            return ec ? c.lexically_normal() : canon;
        }
    }
    return {};
}

void AppendLog(const std::wstring& msg) {
    if (!g_app.logEdit) return;
    int len = GetWindowTextLengthW(g_app.logEdit);
    SendMessageW(g_app.logEdit, EM_SETSEL, static_cast<WPARAM>(len), static_cast<LPARAM>(len));
    std::wstring line = msg + L"\r\n";
    SendMessageW(g_app.logEdit, EM_REPLACESEL, FALSE, reinterpret_cast<LPARAM>(line.c_str()));
}

fs::path GetSelectedDir() {
    if (!g_app.pathEdit) return {};
    int len = GetWindowTextLengthW(g_app.pathEdit);
    if (len <= 0) return {};
    std::wstring buf(static_cast<size_t>(len) + 1, L'\0');
    GetWindowTextW(g_app.pathEdit, buf.data(), len + 1);
    buf.resize(static_cast<size_t>(len));
    std::wstring trimmed = TrimWs(buf);
    if (trimmed.empty()) return {};
    return fs::path(trimmed);
}

struct RuntimeVersion {
    int major = 0;
    int minor = 0;
    int patch = 0;
    bool hasTag = false;
    std::wstring text;
};

int CompareVersions(const RuntimeVersion& a, const RuntimeVersion& b) {
    if (a.hasTag != b.hasTag) return a.hasTag ? 1 : -1;
    if (!a.hasTag) return 0;
    if (a.major != b.major) return (a.major > b.major) ? 1 : -1;
    if (a.minor != b.minor) return (a.minor > b.minor) ? 1 : -1;
    if (a.patch != b.patch) return (a.patch > b.patch) ? 1 : -1;
    return 0;
}

RuntimeVersion ReadDllVersion(const fs::path& dllPath) {
    RuntimeVersion v;
    v.text = Tr().oldVerName;
    std::ifstream f(dllPath, std::ios::binary);
    if (!f) return v;
    f.seekg(0, std::ios::end);
    const std::streamoff sz = f.tellg();
    if (sz <= 0 || sz > 64 * 1024 * 1024) return v;
    f.seekg(0, std::ios::beg);
    std::string buf(static_cast<size_t>(sz), '\0');
    if (!f.read(buf.data(), sz)) return v;

    constexpr char kPrefix[] = "TDVR_RUNTIME_VERSION=";
    const size_t prefixLen = sizeof(kPrefix) - 1;
    size_t pos = buf.find(kPrefix);
    while (pos != std::string::npos) {
        size_t p = pos + prefixLen;
        if (p < buf.size() && buf[p] >= '0' && buf[p] <= '9') {
            int maj = 0, min = 0, pat = 0;
            size_t end = p;
            while (end < buf.size() && buf[end] >= '0' && buf[end] <= '9') {
                maj = maj * 10 + (buf[end] - '0');
                ++end;
            }
            if (end < buf.size() && buf[end] == '.') {
                ++end;
                size_t p2 = end;
                while (end < buf.size() && buf[end] >= '0' && buf[end] <= '9') {
                    min = min * 10 + (buf[end] - '0');
                    ++end;
                }
                if (end > p2 && end < buf.size() && buf[end] == '.') {
                    ++end;
                    size_t p3 = end;
                    while (end < buf.size() && buf[end] >= '0' && buf[end] <= '9') {
                        pat = pat * 10 + (buf[end] - '0');
                        ++end;
                    }
                    if (end > p3) {
                        v.major = maj;
                        v.minor = min;
                        v.patch = pat;
                        v.hasTag = true;
                        v.text = L"v" + std::to_wstring(maj) + L"." +
                                 std::to_wstring(min) + L"." +
                                 std::to_wstring(pat);
                        return v;
                    }
                }
            }
        }
        pos = buf.find(kPrefix, pos + prefixLen);
    }
    return v;
}

std::wstring FormatTwo(const wchar_t* fmt, const std::wstring& a, const std::wstring& b) {
    wchar_t buf[512]{};
    swprintf(buf, 512, fmt, a.c_str(), b.c_str());
    return buf;
}

void UpdateStatusUi() {
    const Strings& s = Tr();
    const fs::path dir = GetSelectedDir();
    const PayloadPaths payload = LocatePayload(g_app.exeDir);
    const bool validDir = IsValidTeardownDir(dir);
    const bool installed = validDir && IsVrInstalled(dir);
    std::error_code ec;
    const bool hasAnyVr = validDir && (fs::exists(dir / L"dxgi.dll", ec) ||
                                       fs::exists(dir / L"shaders" / L"depth_reproject.hlsl", ec) ||
                                       fs::exists(dir / L"shaders" / L"stereo_hands.hlsl", ec));

    std::wstring status;
    if (!payload.valid) {
        status = s.statusNoPayload;
    } else if (dir.empty()) {
        status = s.statusNotFound;
    } else if (!validDir) {
        status = s.statusInvalid;
    } else {
        const RuntimeVersion payVer = ReadDllVersion(payload.dll);
        if (installed) {
            const RuntimeVersion instVer = ReadDllVersion(dir / L"dxgi.dll");
            const int cmp = CompareVersions(instVer, payVer);
            if (cmp < 0) {
                status = FormatTwo(s.statusUpgrade, instVer.text, payVer.text);
            } else if (cmp > 0) {
                status = FormatTwo(s.statusDowngrade, instVer.text, payVer.text);
            } else {
                status = std::wstring(s.statusInstalled) + instVer.text + L".";
            }
        } else {
            status = std::wstring(s.statusReady) + payVer.text + L".";
        }
    }

    SetWindowTextW(g_app.statusLbl, status.c_str());
    EnableWindow(g_app.installBtn, (payload.valid && validDir) ? TRUE : FALSE);
    EnableWindow(g_app.removeBtn, hasAnyVr ? TRUE : FALSE);
    EnableWindow(g_app.openDirBtn, validDir ? TRUE : FALSE);
}

void ApplyLanguage() {
    const Strings& s = Tr();
    SetWindowTextW(g_app.hwnd, s.winTitle);
    SetWindowTextW(g_app.titleLbl, s.header);
    SetWindowTextW(g_app.pathLbl, s.pathLabel);
    SetWindowTextW(g_app.browseBtn, s.browseBtn);
    SetWindowTextW(g_app.autoBtn, s.findBtn);
    SetWindowTextW(g_app.installBtn, s.installBtn);
    SetWindowTextW(g_app.removeBtn, s.removeBtn);
    SetWindowTextW(g_app.openDirBtn, s.openDirBtn);
    UpdateStatusUi();
}

void PromptElevateIfNeeded(DWORD err) {
    if (err != ERROR_ACCESS_DENIED) return;
    const Strings& s = Tr();
    int res = MessageBoxW(g_app.hwnd, s.askElevate, s.winTitle, MB_ICONWARNING | MB_YESNO);
    if (res == IDYES) {
        std::wstring exePath(MAX_PATH, L'\0');
        DWORD len = GetModuleFileNameW(nullptr, exePath.data(), static_cast<DWORD>(exePath.size()));
        if (len > 0) {
            exePath.resize(len);
            HINSTANCE hi = ShellExecuteW(
                g_app.hwnd, L"runas", exePath.c_str(), nullptr, g_app.exeDir.c_str(), SW_SHOWNORMAL);
            if (reinterpret_cast<INT_PTR>(hi) > 32) {
                PostMessageW(g_app.hwnd, WM_CLOSE, 0, 0);
            }
        }
    }
}

bool CopyFileWithCheck(const fs::path& src, const fs::path& dst, DWORD& outErr) {
    if (CopyFileW(src.c_str(), dst.c_str(), FALSE)) {
        outErr = ERROR_SUCCESS;
        return true;
    }
    outErr = GetLastError();
    return false;
}

void DoInstall() {
    const Strings& s = Tr();
    const fs::path dir = GetSelectedDir();
    if (!IsValidTeardownDir(dir)) {
        MessageBoxW(g_app.hwnd, s.errBadDir, s.winTitle, MB_ICONERROR);
        return;
    }
    const PayloadPaths payload = LocatePayload(g_app.exeDir);
    if (!payload.valid) {
        MessageBoxW(g_app.hwnd, s.errNoPayload, s.winTitle, MB_ICONERROR);
        return;
    }
    if (IsTeardownRunning()) {
        MessageBoxW(g_app.hwnd, s.warnRunningInstall, s.winTitle, MB_ICONWARNING);
        AppendLog(s.logCancelRunning);
        return;
    }

    const fs::path dstDll = dir / L"dxgi.dll";
    const fs::path bakDll = dir / L"dxgi.dll.tdvr_bak";
    const fs::path dstShaders = dir / L"shaders";
    const fs::path dstReproj = dstShaders / L"depth_reproject.hlsl";
    const fs::path dstHands = dstShaders / L"stereo_hands.hlsl";

    std::error_code ec;
    if (fs::is_regular_file(dstDll, ec) &&
        !fs::is_regular_file(dstReproj, ec) &&
        !fs::is_regular_file(bakDll, ec)) {
        if (CopyFileW(dstDll.c_str(), bakDll.c_str(), TRUE)) {
            AppendLog(s.logBackup);
        }
    } else if (fs::is_regular_file(dstDll, ec) && fs::is_regular_file(dstReproj, ec)) {
        const RuntimeVersion payVer = ReadDllVersion(payload.dll);
        const RuntimeVersion instVer = ReadDllVersion(dstDll);
        if (CompareVersions(instVer, payVer) > 0) {
            const std::wstring msg = FormatTwo(s.askDowngrade, instVer.text, payVer.text);
            int res = MessageBoxW(g_app.hwnd, msg.c_str(), s.winTitle, MB_ICONWARNING | MB_YESNO | MB_DEFBUTTON2);
            if (res != IDYES) {
                AppendLog(s.logCancelDowngrade);
                return;
            }
        }
    }

    fs::create_directories(dstShaders, ec);
    if (ec) {
        AppendLog(std::wstring(s.errMkdir) + Utf8ToWide(ec.message()));
        if (!fs::is_directory(dstShaders)) {
            PromptElevateIfNeeded(ERROR_ACCESS_DENIED);
            return;
        }
    }

    DWORD err = ERROR_SUCCESS;
    if (!CopyFileWithCheck(payload.dll, dstDll, err)) {
        AppendLog(std::wstring(s.errCopyDll) + std::to_wstring(err) + L").");
        PromptElevateIfNeeded(err);
        return;
    }
    if (!CopyFileWithCheck(payload.reprojectShader, dstReproj, err)) {
        AppendLog(std::wstring(s.errCopyReproj) + std::to_wstring(err) + L").");
        PromptElevateIfNeeded(err);
        return;
    }
    if (!CopyFileWithCheck(payload.handsShader, dstHands, err)) {
        AppendLog(std::wstring(s.errCopyHands) + std::to_wstring(err) + L").");
        PromptElevateIfNeeded(err);
        return;
    }

    AppendLog(s.logInstalled);
    AppendLog(L"     " + dir.wstring());
    UpdateStatusUi();
    MessageBoxW(g_app.hwnd, s.msgInstalled, s.winTitle, MB_ICONINFORMATION);
}

void DoRemove() {
    const Strings& s = Tr();
    const fs::path dir = GetSelectedDir();
    if (!IsValidTeardownDir(dir)) return;
    if (IsTeardownRunning()) {
        MessageBoxW(g_app.hwnd, s.warnRunningRemove, s.winTitle, MB_ICONWARNING);
        AppendLog(s.logCancelRemove);
        return;
    }

    int confirm = MessageBoxW(g_app.hwnd, s.askRemove, s.winTitle, MB_ICONQUESTION | MB_YESNO);
    if (confirm != IDYES) return;

    const fs::path dstDll = dir / L"dxgi.dll";
    const fs::path bakDll = dir / L"dxgi.dll.tdvr_bak";
    const fs::path dstShaders = dir / L"shaders";

    DWORD lastErr = ERROR_SUCCESS;
    auto removeOne = [&](const fs::path& p) {
        std::error_code ec;
        if (fs::exists(p, ec)) {
            if (!DeleteFileW(p.c_str())) {
                lastErr = GetLastError();
                AppendLog(std::wstring(s.errDelete) + p.filename().wstring() + L" (" + std::to_wstring(lastErr) + L").");
            }
        }
    };

    removeOne(dstDll);
    removeOne(dstShaders / L"depth_reproject.hlsl");
    removeOne(dstShaders / L"stereo_hands.hlsl");

    std::error_code ec;
    if (fs::is_directory(dstShaders, ec) && fs::is_empty(dstShaders, ec)) {
        RemoveDirectoryW(dstShaders.c_str());
    }

    if (fs::is_regular_file(bakDll, ec) && !fs::exists(dstDll, ec)) {
        if (MoveFileW(bakDll.c_str(), dstDll.c_str())) {
            AppendLog(s.logRestored);
        }
    }

    if (lastErr != ERROR_SUCCESS) {
        PromptElevateIfNeeded(lastErr);
    } else {
        AppendLog(s.logRemoved);
        MessageBoxW(g_app.hwnd, s.msgRemoved, s.winTitle, MB_ICONINFORMATION);
    }
    UpdateStatusUi();
}

void DoBrowse() {
    const Strings& s = Tr();
    IFileOpenDialog* dlg = nullptr;
    HRESULT hr = CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&dlg));
    if (SUCCEEDED(hr) && dlg) {
        DWORD opts = 0;
        if (SUCCEEDED(dlg->GetOptions(&opts))) {
            dlg->SetOptions(opts | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST);
        }
        dlg->SetTitle(s.browseTitle);
        hr = dlg->Show(g_app.hwnd);
        if (SUCCEEDED(hr)) {
            IShellItem* item = nullptr;
            if (SUCCEEDED(dlg->GetResult(&item)) && item) {
                PWSTR pszPath = nullptr;
                if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &pszPath)) && pszPath) {
                    SetWindowTextW(g_app.pathEdit, pszPath);
                    AppendLog(std::wstring(s.logPicked) + std::wstring(pszPath));
                    CoTaskMemFree(pszPath);
                }
                item->Release();
            }
        }
        dlg->Release();
    }
    UpdateStatusUi();
}

void DoAutoFind() {
    const Strings& s = Tr();
    fs::path found = AutoFindTeardownDir();
    if (!found.empty()) {
        SetWindowTextW(g_app.pathEdit, found.c_str());
        AppendLog(std::wstring(s.logFound) + found.wstring());
    } else {
        AppendLog(s.logNotFound);
    }
    UpdateStatusUi();
}

void DoOpenDir() {
    fs::path dir = GetSelectedDir();
    if (IsValidTeardownDir(dir)) {
        ShellExecuteW(g_app.hwnd, L"open", dir.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
    }
}

HFONT CreateUiFont(int height, bool bold, const wchar_t* face) {
    return CreateFontW(
        height, 0, 0, 0,
        bold ? FW_SEMIBOLD : FW_NORMAL,
        FALSE, FALSE, FALSE,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
        CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, face);
}

void ApplyFont(HWND ctrl, HFONT font) {
    SendMessageW(ctrl, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
}

LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
    case WM_CREATE: {
        g_app.hwnd = hwnd;
        g_app.fontUi   = CreateUiFont(-15, false, L"Segoe UI");
        g_app.fontBold = CreateUiFont(-16, true,  L"Segoe UI");
        g_app.fontMono = CreateUiFont(-13, false, L"Consolas");

        g_app.titleLbl = CreateWindowExW(0, L"STATIC", L"",
                                         WS_CHILD | WS_VISIBLE, 18, 14, 524, 24, hwnd,
                                         reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdTitleLbl)), nullptr, nullptr);
        ApplyFont(g_app.titleLbl, g_app.fontBold);

        g_app.pathLbl = CreateWindowExW(0, L"STATIC", L"",
                                        WS_CHILD | WS_VISIBLE, 18, 46, 524, 20, hwnd,
                                        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdPathLbl)), nullptr, nullptr);
        ApplyFont(g_app.pathLbl, g_app.fontUi);

        g_app.pathEdit = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"",
                                         WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL,
                                         18, 70, 360, 28, hwnd,
                                         reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdPathEdit)), nullptr, nullptr);
        ApplyFont(g_app.pathEdit, g_app.fontUi);

        g_app.browseBtn = CreateWindowExW(0, L"BUTTON", L"",
                                          WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                                          386, 69, 86, 30, hwnd,
                                          reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdBrowseBtn)), nullptr, nullptr);
        ApplyFont(g_app.browseBtn, g_app.fontUi);

        g_app.autoBtn = CreateWindowExW(0, L"BUTTON", L"",
                                        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                                        478, 69, 64, 30, hwnd,
                                        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdAutoBtn)), nullptr, nullptr);
        ApplyFont(g_app.autoBtn, g_app.fontUi);

        g_app.statusLbl = CreateWindowExW(0, L"STATIC", L"",
                                          WS_CHILD | WS_VISIBLE,
                                          18, 108, 524, 22, hwnd,
                                          reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdStatusLbl)), nullptr, nullptr);
        ApplyFont(g_app.statusLbl, g_app.fontUi);

        g_app.installBtn = CreateWindowExW(0, L"BUTTON", L"",
                                           WS_CHILD | WS_VISIBLE | BS_DEFPUSHBUTTON,
                                           18, 138, 180, 36, hwnd,
                                           reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdInstallBtn)), nullptr, nullptr);
        ApplyFont(g_app.installBtn, g_app.fontBold);

        g_app.removeBtn = CreateWindowExW(0, L"BUTTON", L"",
                                          WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                                          208, 138, 140, 36, hwnd,
                                          reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRemoveBtn)), nullptr, nullptr);
        ApplyFont(g_app.removeBtn, g_app.fontUi);

        g_app.openDirBtn = CreateWindowExW(0, L"BUTTON", L"",
                                           WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                                           358, 138, 184, 36, hwnd,
                                           reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdOpenDirBtn)), nullptr, nullptr);
        ApplyFont(g_app.openDirBtn, g_app.fontUi);

        g_app.logEdit = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"",
                                        WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL,
                                        18, 188, 524, 118, hwnd,
                                        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdLogEdit)), nullptr, nullptr);
        ApplyFont(g_app.logEdit, g_app.fontMono);

        ApplyLanguage();
        const PayloadPaths payload = LocatePayload(g_app.exeDir);
        AppendLog(payload.valid ? Tr().logPayloadOk : Tr().logPayloadErr);
        DoAutoFind();
        return 0;
    }

    case WM_COMMAND: {
        const int id = LOWORD(wParam);
        const int code = HIWORD(wParam);
        if (id == kIdPathEdit && code == EN_CHANGE) {
            UpdateStatusUi();
        } else if (id == kIdBrowseBtn) {
            DoBrowse();
        } else if (id == kIdAutoBtn) {
            DoAutoFind();
        } else if (id == kIdInstallBtn) {
            DoInstall();
        } else if (id == kIdRemoveBtn) {
            DoRemove();
        } else if (id == kIdOpenDirBtn) {
            DoOpenDir();
        }
        return 0;
    }

    case WM_DESTROY:
        if (g_app.fontUi) DeleteObject(g_app.fontUi);
        if (g_app.fontBold) DeleteObject(g_app.fontBold);
        if (g_app.fontMono) DeleteObject(g_app.fontMono);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wParam, lParam);
}

int RunCheckCli() {
    const PayloadPaths payload = LocatePayload(g_app.exeDir);
    const fs::path found = AutoFindTeardownDir();
    const bool valid = IsValidTeardownDir(found);
    const bool installed = valid && IsVrInstalled(found);
    const bool running = IsTeardownRunning();

    std::string out;
    out += "lang=" + std::string(g_app.isRu ? "ru" : "en") + "\n";
    out += "payload_valid=" + std::string(payload.valid ? "1" : "0") + "\n";
    if (payload.valid) {
        out += "payload_ver=" + WideToUtf8(ReadDllVersion(payload.dll).text) + "\n";
    }
    out += "game_found=" + std::string(valid ? "1" : "0") + "\n";
    out += "game_dir=" + WideToUtf8(found.wstring()) + "\n";
    out += "vr_installed=" + std::string(installed ? "1" : "0") + "\n";
    if (installed) {
        const RuntimeVersion iv = ReadDllVersion(found / L"dxgi.dll");
        out += "installed_ver=" + WideToUtf8(iv.text) + "\n";
        if (payload.valid) {
            const int cmp = CompareVersions(iv, ReadDllVersion(payload.dll));
            out += "ver_cmp=" + std::to_string(cmp) + "\n";
        }
    }
    out += "teardown_running=" + std::string(running ? "1" : "0") + "\n";

    HANDLE hOut = GetStdHandle(STD_OUTPUT_HANDLE);
    if (hOut && hOut != INVALID_HANDLE_VALUE) {
        DWORD written = 0;
        WriteFile(hOut, out.data(), static_cast<DWORD>(out.size()), &written, nullptr);
    }
    return (payload.valid && valid) ? 0 : 1;
}

} // namespace

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE, PWSTR cmdLine, int nCmdShow) {
    g_app.exeDir = GetExeDir();
    g_app.isRu = DetectSystemRussian();

    if (cmdLine && wcsstr(cmdLine, L"--en") != nullptr) g_app.isRu = false;
    if (cmdLine && wcsstr(cmdLine, L"--ru") != nullptr) g_app.isRu = true;
    if (cmdLine && wcsstr(cmdLine, L"--check") != nullptr) {
        return RunCheckCli();
    }

    CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    INITCOMMONCONTROLSEX icc{ sizeof(icc), ICC_STANDARD_CLASSES };
    InitCommonControlsEx(&icc);

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
    wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
    wc.lpszClassName = kWindowClass;
    RegisterClassExW(&wc);

    const DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT rc{ 0, 0, 560, 324 };
    AdjustWindowRect(&rc, style, FALSE);
    const int winW = rc.right - rc.left;
    const int winH = rc.bottom - rc.top;
    const int scrW = GetSystemMetrics(SM_CXSCREEN);
    const int scrH = GetSystemMetrics(SM_CYSCREEN);

    HWND hwnd = CreateWindowExW(
        0, kWindowClass, Tr().winTitle, style,
        (scrW - winW) / 2, (scrH - winH) / 2, winW, winH,
        nullptr, nullptr, hInst, nullptr);
    if (!hwnd) {
        CoUninitialize();
        return 1;
    }

    ShowWindow(hwnd, nCmdShow);
    UpdateWindow(hwnd);

    MSG msg{};
    while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }

    CoUninitialize();
    return 0;
}
