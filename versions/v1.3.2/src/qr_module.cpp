// QR 판정 모듈 구현 - qr_module.h 참고
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <direct.h>

#include "qr_module.h"
#include "version.h"
#include "imgui.h"
#include <GLFW/glfw3.h>   // OpenGL 1.1 헤더 (텍스처 업로드용)

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/wechat_qrcode.hpp>

#include <atomic>
#include <cmath>
#include <chrono>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <time.h>

extern void AddLog(const char* fmt, ...);   // main.cpp

QrSettings g_qr_cfg;

namespace {

const int  kResW[] = {640, 800, 1024, 1280, 1280, 1600, 1920};
const int  kResH[] = {480, 600, 768, 720, 960, 1200, 1080};
const char* kResName[] = {"640x480", "800x600", "1024x768", "1280x720", "1280x960", "1600x1200", "1920x1080"};
const int  kResCount = (int)(sizeof(kResW) / sizeof(kResW[0]));
const char* kModelFiles[] = {"detect_2021nov.prototxt", "detect_2021nov.caffemodel",
                             "sr_2021nov.prototxt", "sr_2021nov.caffemodel"};
const size_t kMaxHistory = 200;

enum QrState { QR_IDLE = 0, QR_WAITING, QR_OK, QR_NG };

struct QrHit { std::string text; std::vector<cv::Point2f> pts; };
struct HistItem { std::string time, result, text, source; };

// --- 카메라 프레임 (카메라 스레드 -> UI 스레드) ---
std::mutex           s_frame_mtx;
cv::Mat              s_frame;
std::vector<QrHit>   s_hits;
uint64_t             s_frame_seq = 0;
std::string          s_cam_status = u8"카메라 준비 중...";
float                s_fps = 0.0f;

// --- 판정 상태 ---
std::mutex           s_state_mtx;
int                  s_state = QR_IDLE;
double               s_trigger_t = 0.0;
double               s_result_t = 0.0;
std::string          s_trigger_src;
bool                 s_trigger_manual = false;   // 화면 버튼으로 시작된 판정인지
bool                 s_trigger_di = false;       // [v1.2.0] DI2 로 시작된 판정인지 (결과는 DO2 로만, RS232 송신 안 함)
std::atomic<bool>    s_qr_ok(false);             // [v1.2.0] DO2 출력용 (s_state == QR_OK)
std::atomic<bool>    s_di_trig_req(false);       // [v1.2.0] DI2 트리거 요청 (EtherCAT 스레드 -> 시리얼 스레드)
std::string          s_last_text;
const char*          s_send_pending = nullptr;   // 시리얼 스레드가 보낼 문자열
std::deque<HistItem> s_hist;
int                  s_count_ok = 0, s_count_ng = 0;

// --- 트리거 판정 때 마지막으로 인식된 QR 확대 이미지 (s_state_mtx 로 보호) ---
cv::Mat              s_crop;            // QR 부분 잘라낸 이미지 (BGR)
std::string          s_crop_text;       // 그 QR 의 인식 문자열
std::string          s_crop_time;       // 인식 시각 HH:MM:SS
uint64_t             s_crop_seq = 0;

// --- 스레드 / 연결 ---
std::atomic<bool>    s_running(false);
std::atomic<int>     s_cam_gen(0), s_ser_gen(0);
std::atomic<bool>    s_ser_connected(false);
std::string          s_model_error;
std::thread          s_cam_thread, s_ser_thread;

// --- [v1.3.0] ROI ---
//  g_qr_cfg.roi_* 는 UI 스레드에서만 쓰고, 카메라 스레드는 s_roi_mtx 로 잠가 읽는다
struct Roi { bool on; float x, y, w, h; };
std::mutex           s_roi_mtx;
std::atomic<bool>    s_roi_edit(false);   // ROI 편집 중: 화면에는 전체 영상 표시 (인식은 계속 ROI 기준)

Roi GetRoi() {
    std::lock_guard<std::mutex> lk(s_roi_mtx);
    return {g_qr_cfg.roi_on, g_qr_cfg.roi_x, g_qr_cfg.roi_y, g_qr_cfg.roi_w, g_qr_cfg.roi_h};
}

// 값 범위 정리: 0~1 안, 최소 크기 2%
Roi ClampRoi(Roi r) {
    const float kMin = 0.02f;
    if (r.w < kMin) r.w = kMin; if (r.h < kMin) r.h = kMin;
    if (r.w > 1.0f) r.w = 1.0f; if (r.h > 1.0f) r.h = 1.0f;
    if (r.x < 0.0f) r.x = 0.0f; if (r.y < 0.0f) r.y = 0.0f;
    if (r.x + r.w > 1.0f) r.x = 1.0f - r.w; if (r.y + r.h > 1.0f) r.y = 1.0f - r.h;
    return r;
}

void SetRoi(const Roi& in) {
    Roi r = ClampRoi(in);
    std::lock_guard<std::mutex> lk(s_roi_mtx);
    g_qr_cfg.roi_on = r.on; g_qr_cfg.roi_x = r.x; g_qr_cfg.roi_y = r.y; g_qr_cfg.roi_w = r.w; g_qr_cfg.roi_h = r.h;
}

cv::Rect RoiRect(const Roi& in, int W, int H) {
    Roi r = ClampRoi(in);
    int x0 = (int)(r.x * W + 0.5f), y0 = (int)(r.y * H + 0.5f);
    int x1 = (int)((r.x + r.w) * W + 0.5f), y1 = (int)((r.y + r.h) * H + 0.5f);
    cv::Rect rc(x0, y0, (std::max)(1, x1 - x0), (std::max)(1, y1 - y0));
    return rc & cv::Rect(0, 0, W, H);
}

// --- UI 텍스처 ---
GLuint               s_tex = 0;
int                  s_tex_w = 0, s_tex_h = 0;
uint64_t             s_tex_seq = (uint64_t)-1;
std::vector<QrHit>   s_tex_hits;
GLuint               s_crop_tex = 0;    // 확대 QR 이미지 텍스처
int                  s_crop_w = 0, s_crop_h = 0;
uint64_t             s_crop_tex_seq = 0;

double NowSec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string ExeDir() {
    char buf[MAX_PATH] = {0};
    GetModuleFileNameA(NULL, buf, MAX_PATH);
    std::string p(buf);
    size_t pos = p.find_last_of("\\/");
    return pos == std::string::npos ? std::string(".") : p.substr(0, pos);
}

bool FileExists(const std::string& p) { return GetFileAttributesA(p.c_str()) != INVALID_FILE_ATTRIBUTES; }

// 모델 폴더: exe 옆 models\ -> 현재 폴더 models\ 순으로 찾는다
std::string FindModelDir() {
    std::string cands[] = {ExeDir() + "\\models", "models", ExeDir() + "\\..\\models"};
    for (auto& d : cands) {
        bool ok = true;
        for (auto f : kModelFiles) if (!FileExists(d + "\\" + f)) { ok = false; break; }
        if (ok) return d;
    }
    return "";
}

void TimeStrings(char* t_b, size_t tn, char* d_b, size_t dn) {
    time_t now = time(NULL); struct tm* ti = localtime(&now);
    strftime(t_b, tn, "%H:%M:%S", ti);
    snprintf(d_b, dn, "%02d-%02d-%02d", ti->tm_year % 100, ti->tm_mon + 1, ti->tm_mday);
}

std::string CsvQuote(const std::string& s) {
    std::string o = "\"";
    for (char c : s) { if (c == '"') o += "\"\""; else if (c == '\r' || c == '\n') o += ' '; else o += c; }
    return o + "\"";
}

// s_state_mtx 잠근 상태에서 호출
void RecordResult(const char* result, const std::string& text) {
    char t_b[32], d_b[32]; TimeStrings(t_b, sizeof(t_b), d_b, sizeof(d_b));
    s_hist.push_front({t_b, result, text, s_trigger_src});
    if (s_hist.size() > kMaxHistory) s_hist.pop_back();
    _mkdir("data");
    std::string fn = std::string("data/qr_") + d_b + ".csv";
    std::ofstream ofs(fn, std::ios::app);
    if (ofs.is_open()) ofs << t_b << "," << result << "," << s_trigger_src << "," << CsvQuote(text) << "\n";
}

void DoTrigger(const char* src, bool manual, bool di = false) {
    std::lock_guard<std::mutex> lk(s_state_mtx);
    if (s_state == QR_WAITING) { AddLog("QR trigger ignored (already waiting) [%s]", src); return; }
    s_state = QR_WAITING;
    s_qr_ok = false;   // 새 판정 시작 -> DO2 OFF
    s_trigger_t = NowSec();
    s_trigger_src = src;
    s_trigger_manual = manual;
    s_trigger_di = di;
    s_last_text.clear();
    AddLog("QR trigger received [%s]", src);
}

// 인식된 QR 꼭짓점을 감싸는 영역(+여백)을 잘라낸다. 꼭짓점이 없으면 전체 프레임
cv::Mat CropQr(const cv::Mat& frame, const QrHit& hit) {
    if (hit.pts.size() < 4) return frame.clone();
    cv::Rect r = cv::boundingRect(hit.pts);
    int m = (int)((std::max)(r.width, r.height) * 0.15f) + 4;
    r.x -= m; r.y -= m; r.width += 2 * m; r.height += 2 * m;
    r &= cv::Rect(0, 0, frame.cols, frame.rows);
    if (r.width < 4 || r.height < 4) return frame.clone();
    return frame(r).clone();
}

// ---------------- 카메라 스레드 ----------------
// 영상 없이 0 으로 채워진(검은) 프레임인지. 실제 어두운 장면은 노이즈 때문에 표준편차가 0 이 아니다
bool IsBlankFrame(const cv::Mat& f) {
    if (f.empty()) return true;
    cv::Mat small; cv::resize(f, small, cv::Size(64, 48), 0, 0, cv::INTER_AREA);
    cv::Scalar m, sd; cv::meanStdDev(small, m, sd);
    return sd[0] < 1.0 && sd[1] < 1.0 && sd[2] < 1.0 && m[0] < 3.0;
}

// [v1.1.2] 장치가 열려도 검은 프레임만 주는 경우가 있어(DSHOW) 실제 영상이 나오는 조합을 순서대로 시도
//   1) MSMF 요청 해상도  2) MSMF 1920x1080 (카메라 기본, Windows 카메라 앱과 같은 경로)  3) DSHOW 요청 해상도
std::string s_cam_mode;   // 성공한 백엔드/해상도 (상태 표시용, 카메라 스레드에서만 사용)

bool OpenCamera(cv::VideoCapture& cap, int idx, int res) {
    struct Try { int api; int w, h; };
    std::vector<Try> tries = {{cv::CAP_MSMF, kResW[res], kResH[res]}};
    if (kResW[res] != 1920 || kResH[res] != 1080) tries.push_back({cv::CAP_MSMF, 1920, 1080});
    tries.push_back({cv::CAP_DSHOW, kResW[res], kResH[res]});
    for (auto& t : tries) {
        const char* api_name = t.api == cv::CAP_MSMF ? "MSMF" : "DSHOW";
        if (!s_running) return false;
        if (cap.open(idx, t.api)) {
            cap.set(cv::CAP_PROP_FRAME_WIDTH, t.w);
            cap.set(cv::CAP_PROP_FRAME_HEIGHT, t.h);
            cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
            cv::Mat f;
            for (int i = 0; i < 5 && s_running; ++i) {
                if (!cap.read(f)) break;            // MSMF 는 영상이 안 오면 read 실패
                if (!IsBlankFrame(f)) {
                    char b[64]; snprintf(b, sizeof(b), "%s %dx%d", api_name, f.cols, f.rows);
                    s_cam_mode = b;
                    if (t.w != kResW[res] || t.h != kResH[res])
                        AddLog("QR camera: %s not supported now, using %s", kResName[res], b);
                    return true;
                }
            }
            AddLog("QR camera %d: %s %dx%d gives no image", idx, api_name, t.w, t.h);
        }
        cap.release();
    }
    return false;
}

void SetCamStatus(const std::string& s) { std::lock_guard<std::mutex> lk(s_frame_mtx); s_cam_status = s; }

void CameraThread() {
    // 프로세스가 REALTIME 우선순위이므로 EtherCAT 주기에 방해되지 않게 낮춘다
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);

    std::unique_ptr<cv::wechat_qrcode::WeChatQRCode> det;
    std::string mdir = FindModelDir();
    if (mdir.empty()) {
        s_model_error = u8"모델 파일을 찾을 수 없습니다 (models 폴더 확인)";
    } else {
        try {
            det.reset(new cv::wechat_qrcode::WeChatQRCode(
                mdir + "\\" + kModelFiles[0], mdir + "\\" + kModelFiles[1],
                mdir + "\\" + kModelFiles[2], mdir + "\\" + kModelFiles[3]));
            AddLog("QR model loaded: %s", mdir.c_str());
        } catch (const cv::Exception& e) {
            s_model_error = std::string(u8"모델 로드 실패: ") + e.what();
        }
    }
    if (!s_model_error.empty()) AddLog("QR: %s", s_model_error.c_str());

    cv::VideoCapture cap;
    int opened_gen = -1;
    double fps_t = NowSec(); int fps_n = 0;
    int blank_n = 0;

    while (s_running) {
        int gen = s_cam_gen.load();
        if (gen != opened_gen) { cap.release(); opened_gen = gen; }
        if (!cap.isOpened()) {
            int idx = g_qr_cfg.cam_index, res = g_qr_cfg.res_idx;
            if (res < 0 || res >= kResCount) res = 0;
            SetCamStatus(u8"카메라 연결 중...");
            if (!OpenCamera(cap, idx, res)) {
                char b[128]; snprintf(b, sizeof(b), u8"카메라 %d번을 열 수 없습니다. 연결 확인", idx);
                SetCamStatus(b);
                for (int i = 0; i < 20 && s_running && s_cam_gen.load() == opened_gen; ++i)
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            AddLog("QR camera %d opened: request %s, actual %s", idx, kResName[res], s_cam_mode.c_str());
            blank_n = 0;
        }

        cv::Mat frame;
        if (!cap.read(frame) || frame.empty()) {
            cap.release();
            AddLog("QR camera read failed, reconnecting");
            SetCamStatus(u8"카메라 영상 수신 실패. 재연결 시도 중...");
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            continue;
        }
        // [v1.1.2] 연결은 됐는데 검은(빈) 프레임만 계속 오면 재연결
        if (IsBlankFrame(frame)) {
            if (++blank_n >= 30) {
                cap.release();
                AddLog("QR camera: blank frames (no image), reconnecting");
                SetCamStatus(u8"카메라 영상 없음(검은 화면). 재연결 시도 중... 계속되면 USB 재연결");
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                continue;
            }
        } else blank_n = 0;
        double t_cap = NowSec();
        if (g_qr_cfg.flip_v) cv::flip(frame, frame, 0);   // 상하 반전 (인식도 반전된 영상 기준)

        // [v1.3.0] ROI: ROI 밖은 검은색으로 채운 영상으로 인식/표시. 편집 중에는 화면에만 전체 영상을 보여준다
        cv::Mat det_frame = frame;
        {
            Roi roi = GetRoi();
            if (roi.on) {
                cv::Rect rc = RoiRect(roi, frame.cols, frame.rows);
                if (rc.width > 0 && rc.height > 0 && rc != cv::Rect(0, 0, frame.cols, frame.rows)) {
                    cv::Mat masked = cv::Mat::zeros(frame.size(), frame.type());
                    frame(rc).copyTo(masked(rc));
                    det_frame = masked;
                }
            }
        }
        cv::Mat disp_frame = s_roi_edit.load() ? frame : det_frame;

        bool waiting; double trig;
        { std::lock_guard<std::mutex> lk(s_state_mtx); waiting = (s_state == QR_WAITING); trig = s_trigger_t; }

        std::vector<QrHit> hits;
        if (det && (waiting || g_qr_cfg.live_detect)) {
            try {
                std::vector<cv::Mat> pts;
                std::vector<std::string> texts = det->detectAndDecode(det_frame, pts);
                for (size_t i = 0; i < texts.size(); ++i) {
                    if (texts[i].empty()) continue;
                    QrHit h; h.text = texts[i];
                    if (i < pts.size() && pts[i].total() >= 8) {
                        cv::Mat p; pts[i].convertTo(p, CV_32F);
                        p = p.reshape(1, 4);
                        for (int r = 0; r < 4; ++r) h.pts.push_back(cv::Point2f(p.at<float>(r, 0), p.at<float>(r, 1)));
                    }
                    hits.push_back(h);
                }
            } catch (const cv::Exception& e) {
                AddLog("QR detect error: %s", e.what());
            }
        }

        // 판정: 트리거 이후 촬영된 프레임에서 1개 이상 인식되면 OK
        if (waiting && !hits.empty() && t_cap >= trig) {
            std::lock_guard<std::mutex> lk(s_state_mtx);
            if (s_state == QR_WAITING) {
                std::string all;
                for (size_t i = 0; i < hits.size(); ++i) { if (i) all += " | "; all += hits[i].text; }
                s_state = QR_OK; s_qr_ok = true; s_result_t = NowSec(); s_last_text = all; s_count_ok++;
                s_send_pending = "qr1end";
                // 확대 표시용: 마지막으로 인식된 QR (여러 개면 목록의 마지막)
                const QrHit& last = hits.back();
                s_crop = CropQr(det_frame, last);
                s_crop_text = last.text;
                { char t_b[32], d_b[32]; TimeStrings(t_b, sizeof(t_b), d_b, sizeof(d_b)); s_crop_time = t_b; }
                s_crop_seq++;
                RecordResult("OK", all);
                AddLog("QR OK (%.2fs): %s", s_result_t - s_trigger_t, all.c_str());
            }
        }

        fps_n++;
        double now = NowSec();
        if (now - fps_t >= 1.0) { s_fps = (float)(fps_n / (now - fps_t)); fps_t = now; fps_n = 0; }

        std::lock_guard<std::mutex> lk(s_frame_mtx);
        s_frame = disp_frame; s_hits.swap(hits); s_frame_seq++;
        char b[160]; snprintf(b, sizeof(b), u8"카메라 %d  %s  %.0f fps%s", g_qr_cfg.cam_index, s_cam_mode.c_str(), s_fps,
                              blank_n > 0 ? u8"  (검은 화면)" : "");
        s_cam_status = b;
    }
    cap.release();
}

// ---------------- RS232 스레드 ----------------
HANDLE OpenPort(const char* port, int baud) {
    char path[64]; snprintf(path, sizeof(path), "\\\\.\\%s", port);
    HANDLE h = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) return h;
    DCB dcb = {0}; dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) { CloseHandle(h); return INVALID_HANDLE_VALUE; }
    dcb.BaudRate = baud; dcb.ByteSize = 8; dcb.StopBits = ONESTOPBIT; dcb.Parity = NOPARITY;
    dcb.fBinary = TRUE; dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE; dcb.fOutxDsrFlow = FALSE; dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE; dcb.fOutX = FALSE; dcb.fInX = FALSE;
    if (!SetCommState(h, &dcb)) { CloseHandle(h); return INVALID_HANDLE_VALUE; }
    // 데이터가 있으면 즉시, 없으면 최대 20ms 대기 후 반환
    COMMTIMEOUTS to = {0};
    to.ReadIntervalTimeout = MAXDWORD; to.ReadTotalTimeoutMultiplier = MAXDWORD; to.ReadTotalTimeoutConstant = 20;
    to.WriteTotalTimeoutConstant = 200;
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    return h;
}

void SerialThread() {
    HANDLE h = INVALID_HANDLE_VALUE;
    int opened_gen = -1;
    double next_try = 0.0;
    std::string rx;

    while (s_running) {
        int gen = s_ser_gen.load();
        if (gen != opened_gen) {
            if (h != INVALID_HANDLE_VALUE) { CloseHandle(h); h = INVALID_HANDLE_VALUE; }
            opened_gen = gen; next_try = 0.0; s_ser_connected = false;
        }
        if (h == INVALID_HANDLE_VALUE && NowSec() >= next_try) {
            h = OpenPort(g_qr_cfg.port, g_qr_cfg.baud);
            if (h != INVALID_HANDLE_VALUE) { s_ser_connected = true; rx.clear(); AddLog("QR RS232 opened: %s %d 8N1", g_qr_cfg.port, g_qr_cfg.baud); }
            else { if (next_try == 0.0) AddLog("QR RS232 open failed: %s", g_qr_cfg.port); next_try = NowSec() + 2.0; }
        }

        // 수신
        if (h != INVALID_HANDLE_VALUE) {
            char buf[256]; DWORD n = 0;
            if (ReadFile(h, buf, sizeof(buf), &n, NULL)) {
                for (DWORD i = 0; i < n; ++i) {
                    char c = buf[i];
                    if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
                    rx += c;
                }
                size_t p;
                while ((p = rx.find("qrtriger")) != std::string::npos || (p = rx.find("qrtrigger")) != std::string::npos) {
                    size_t len = rx.compare(p, 9, "qrtrigger") == 0 ? 9 : 8;
                    rx.erase(0, p + len);
                    DoTrigger("RS232", false);
                }
                if (rx.size() > 64) rx.erase(0, rx.size() - 16);
            } else {
                AddLog("QR RS232 read error, reconnecting");
                CloseHandle(h); h = INVALID_HANDLE_VALUE; s_ser_connected = false; next_try = NowSec() + 2.0;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        // [v1.2.0] DI2 기동 신호 (EtherCAT 스레드는 요청만 하고 여기서 처리 -> EtherCAT 주기에 잠금 대기 없음)
        if (s_di_trig_req.exchange(false)) DoTrigger("DI2", false, true);

        // 타임아웃 판정 및 송신
        const char* msg = nullptr;
        {
            std::lock_guard<std::mutex> lk(s_state_mtx);
            if (s_state == QR_WAITING && NowSec() - s_trigger_t >= g_qr_cfg.timeout_s) {
                s_state = QR_NG; s_qr_ok = false; s_result_t = NowSec(); s_last_text.clear(); s_count_ng++;
                s_send_pending = "qr2end";
                RecordResult("NG", "");
                AddLog("QR NG (timeout %.1fs)", g_qr_cfg.timeout_s);
            }
            msg = s_send_pending; s_send_pending = nullptr;
            // 화면 버튼 트리거는 기본적으로 화면 판정만 (설정 시 RS232 송신)
            if (msg && s_trigger_manual && !g_qr_cfg.manual_send) {
                AddLog("QR result %s (button trigger, not sent to RS232)", msg);
                msg = nullptr;
            }
            // [v1.2.0] DI2 트리거 결과는 DO2 로 출력하고 RS232 로는 보내지 않는다
            if (msg && s_trigger_di) {
                AddLog("QR result %s (DI2 trigger -> DO2 %s, not sent to RS232)", msg, s_qr_ok.load() ? "ON" : "OFF");
                msg = nullptr;
            }
        }
        if (msg) {
            std::string out = std::string(msg) + "\r\n";
            DWORD w = 0;
            if (h != INVALID_HANDLE_VALUE && WriteFile(h, out.data(), (DWORD)out.size(), &w, NULL) && w == out.size())
                AddLog("QR RS232 sent: %s", msg);
            else
                AddLog("QR RS232 send FAILED: %s (port %s)", msg, g_qr_cfg.port);
        }
    }
    if (h != INVALID_HANDLE_VALUE) CloseHandle(h);
    s_ser_connected = false;
}

// ---------------- UI ----------------
void UploadTexture(GLuint& tex, const cv::Mat& bgr, GLint filter) {
    cv::Mat rgba; cv::cvtColor(bgr, rgba, cv::COLOR_BGR2RGBA);
    if (!tex) {
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
    }
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, rgba.cols, rgba.rows, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
}

void UpdateTexture() {
    cv::Mat frame; uint64_t seq;
    {
        std::lock_guard<std::mutex> lk(s_frame_mtx);
        seq = s_frame_seq;
        if (seq == s_tex_seq || s_frame.empty()) return;
        frame = s_frame.clone(); s_tex_hits = s_hits;
    }
    s_tex_seq = seq;
    UploadTexture(s_tex, frame, GL_LINEAR);
    s_tex_w = frame.cols; s_tex_h = frame.rows;
}

// 트리거 판정으로 새 QR 확대 이미지가 생기면 텍스처 갱신
void UpdateCropTexture() {
    cv::Mat crop;
    {
        std::lock_guard<std::mutex> lk(s_state_mtx);
        if (s_crop_seq == s_crop_tex_seq || s_crop.empty()) return;
        crop = s_crop.clone(); s_crop_tex_seq = s_crop_seq;
    }
    // 확대 시 QR 모듈 경계가 선명하도록 NEAREST
    UploadTexture(s_crop_tex, crop, GL_NEAREST);
    s_crop_w = crop.cols; s_crop_h = crop.rows;
}

void DrawLampSmall(const char* label, bool on) {
    ImGui::TextUnformatted(label); ImGui::SameLine();
    ImVec2 p = ImGui::GetCursorScreenPos(); float s = ImGui::GetTextLineHeight();
    ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + s * 0.5f, p.y + s * 0.5f), s * 0.4f,
        on ? IM_COL32(0, 190, 0, 255) : IM_COL32(210, 60, 60, 255));
    ImGui::Dummy(ImVec2(s, s));
}

// [v1.3.0] 카메라 영상 위 ROI 편집. 바로 앞 항목이 영상 크기의 InvisibleButton 이어야 한다
//   모서리/변 드래그 = 크기 조절, 안쪽 드래그 = 이동, 바깥 드래그 = 새로 그리기. 마우스를 놓으면 저장
void RoiEditor(ImVec2 p, ImVec2 sz) {
    enum { M_NONE = 0, M_EDGE, M_MOVE, M_NEW };
    static int   mode = M_NONE, edges = 0;   // edges: 1=왼 2=오 4=위 8=아래
    static Roi   start;
    static float sx = 0, sy = 0;

    ImGuiIO& io = ImGui::GetIO();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    Roi r = GetRoi();
    if (!r.on) r = {false, 0.0f, 0.0f, 1.0f, 1.0f};   // ROI 꺼져 있으면 전체 화면에서 시작
    float rx0 = p.x + r.x * sz.x, ry0 = p.y + r.y * sz.y;
    float rx1 = p.x + (r.x + r.w) * sz.x, ry1 = p.y + (r.y + r.h) * sz.y;
    float mx = (io.MousePos.x - p.x) / sz.x, my = (io.MousePos.y - p.y) / sz.y;
    if (mx < 0) mx = 0; if (mx > 1) mx = 1; if (my < 0) my = 0; if (my > 1) my = 1;

    // 마우스 위치의 조작 종류
    const float tol = 12.0f;
    ImVec2 m = io.MousePos;
    bool in_y = m.y > ry0 - tol && m.y < ry1 + tol, in_x = m.x > rx0 - tol && m.x < rx1 + tol;
    int hov = 0;
    if (in_y) { if (fabsf(m.x - rx0) < tol) hov |= 1; else if (fabsf(m.x - rx1) < tol) hov |= 2; }
    if (in_x) { if (fabsf(m.y - ry0) < tol) hov |= 4; else if (fabsf(m.y - ry1) < tol) hov |= 8; }
    bool inside = m.x > rx0 && m.x < rx1 && m.y > ry0 && m.y < ry1;

    if (ImGui::IsItemHovered() || mode != M_NONE) {
        int e = mode == M_EDGE ? edges : hov;
        if ((e & 3) && (e & 12)) ImGui::SetMouseCursor(((e & 1) != 0) == ((e & 4) != 0) ? ImGuiMouseCursor_ResizeNWSE : ImGuiMouseCursor_ResizeNESW);
        else if (e & 3) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        else if (e & 12) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        else if (mode == M_MOVE || (mode == M_NONE && inside)) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
    }

    if (ImGui::IsItemActivated()) {
        start = r; sx = mx; sy = my;
        if (hov) { mode = M_EDGE; edges = hov; }
        else if (inside) mode = M_MOVE;
        else mode = M_NEW;
    }
    if (mode != M_NONE && ImGui::IsItemActive()) {
        Roi n = start; n.on = true;
        float dx = mx - sx, dy = my - sy;
        if (mode == M_MOVE) {
            n.x = start.x + dx; n.y = start.y + dy;
            if (n.x < 0) n.x = 0; if (n.y < 0) n.y = 0;
            if (n.x + n.w > 1) n.x = 1 - n.w; if (n.y + n.h > 1) n.y = 1 - n.h;
        } else {
            float x0 = start.x, y0 = start.y, x1 = start.x + start.w, y1 = start.y + start.h;
            if (mode == M_NEW) { x0 = (std::min)(sx, mx); x1 = (std::max)(sx, mx); y0 = (std::min)(sy, my); y1 = (std::max)(sy, my); }
            else {
                if (edges & 1) x0 = (std::min)(mx, x1 - 0.02f);
                if (edges & 2) x1 = (std::max)(mx, x0 + 0.02f);
                if (edges & 4) y0 = (std::min)(my, y1 - 0.02f);
                if (edges & 8) y1 = (std::max)(my, y0 + 0.02f);
            }
            n.x = x0; n.y = y0; n.w = x1 - x0; n.h = y1 - y0;
        }
        SetRoi(n);
    }
    if (mode != M_NONE && ImGui::IsItemDeactivated()) {
        mode = M_NONE;
        QrSaveSettings();
        Roi s = GetRoi();
        AddLog("QR ROI set: x=%.3f y=%.3f w=%.3f h=%.3f", s.x, s.y, s.w, s.h);
    }

    // 그리기: ROI 밖은 반투명 어둡게(편집 중에는 전체 영상), ROI 테두리 + 모서리 핸들
    r = GetRoi(); if (!r.on) r = {false, 0.0f, 0.0f, 1.0f, 1.0f};
    rx0 = p.x + r.x * sz.x; ry0 = p.y + r.y * sz.y; rx1 = p.x + (r.x + r.w) * sz.x; ry1 = p.y + (r.y + r.h) * sz.y;
    ImU32 shade = IM_COL32(0, 0, 0, 150);
    dl->AddRectFilled(p, ImVec2(p.x + sz.x, ry0), shade);
    dl->AddRectFilled(ImVec2(p.x, ry1), ImVec2(p.x + sz.x, p.y + sz.y), shade);
    dl->AddRectFilled(ImVec2(p.x, ry0), ImVec2(rx0, ry1), shade);
    dl->AddRectFilled(ImVec2(rx1, ry0), ImVec2(p.x + sz.x, ry1), shade);
    ImU32 col = IM_COL32(255, 210, 0, 255);
    dl->AddRect(ImVec2(rx0, ry0), ImVec2(rx1, ry1), col, 0.0f, 0, 3.0f);
    float hs = 7.0f;
    ImVec2 c[4] = {ImVec2(rx0, ry0), ImVec2(rx1, ry0), ImVec2(rx0, ry1), ImVec2(rx1, ry1)};
    for (auto& q : c) dl->AddRectFilled(ImVec2(q.x - hs, q.y - hs), ImVec2(q.x + hs, q.y + hs), col);
    dl->AddText(ImVec2(p.x + 8, p.y + 6), col, u8"ROI 편집: 드래그로 이동/크기조절, 바깥에서 드래그하면 새로 그리기");
}

} // namespace

// ================= 공개 함수 =================
void QrLoadSettings() {
    std::ifstream ifs("data/qr_settings.txt");
    if (!ifs.is_open()) return;
    std::string port; int live = 0, msend = 0, flip = 1;
    ifs >> g_qr_cfg.cam_index >> g_qr_cfg.res_idx >> port >> g_qr_cfg.baud >> g_qr_cfg.timeout_s >> live >> msend >> flip;
    // [v1.3.0] ROI (이전 버전 설정 파일에는 없음 -> 기본값 유지)
    int roi_on = 0; float rx = 0, ry = 0, rw = 1, rh = 1;
    if (ifs >> roi_on >> rx >> ry >> rw >> rh) SetRoi({roi_on != 0, rx, ry, rw, rh});
    g_qr_cfg.manual_send = (msend != 0);
    g_qr_cfg.flip_v = (flip != 0);
    if (!port.empty()) { strncpy(g_qr_cfg.port, port.c_str(), sizeof(g_qr_cfg.port) - 1); g_qr_cfg.port[sizeof(g_qr_cfg.port) - 1] = 0; }
    if (g_qr_cfg.res_idx < 0 || g_qr_cfg.res_idx >= kResCount) g_qr_cfg.res_idx = 0;
    if (g_qr_cfg.baud <= 0) g_qr_cfg.baud = 9600;
    if (g_qr_cfg.timeout_s <= 0.0f) g_qr_cfg.timeout_s = 3.0f;
    g_qr_cfg.live_detect = (live != 0);
}

void QrSaveSettings() {
    _mkdir("data");
    std::ofstream ofs("data/qr_settings.txt");
    if (ofs.is_open())
        ofs << g_qr_cfg.cam_index << "\n" << g_qr_cfg.res_idx << "\n" << g_qr_cfg.port << "\n"
            << g_qr_cfg.baud << "\n" << g_qr_cfg.timeout_s << "\n" << (g_qr_cfg.live_detect ? 1 : 0) << "\n"
            << (g_qr_cfg.manual_send ? 1 : 0) << "\n" << (g_qr_cfg.flip_v ? 1 : 0) << "\n"
            << (g_qr_cfg.roi_on ? 1 : 0) << "\n" << g_qr_cfg.roi_x << "\n" << g_qr_cfg.roi_y << "\n"
            << g_qr_cfg.roi_w << "\n" << g_qr_cfg.roi_h << "\n";
}

void QrStart() {
    if (s_running.exchange(true)) return;
    // [v1.1.2] MSMF 하드웨어 변환을 끄면 이 카메라(HDMI USB Camera)가 MSMF 로 정상 동작 (켜면 프레임 수신 멈춤)
    //          OpenCV videoio 가 처음 쓰이기 전에 설정해야 하므로 카메라 스레드 시작 전에 둔다
    _putenv_s("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0");
    SetEnvironmentVariableA("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0");
    s_cam_thread = std::thread(CameraThread);
    s_ser_thread = std::thread(SerialThread);
}

void QrStop() {
    s_running = false;
    if (s_cam_thread.joinable()) s_cam_thread.join();
    if (s_ser_thread.joinable()) s_ser_thread.join();
    if (s_tex) { glDeleteTextures(1, &s_tex); s_tex = 0; }
    if (s_crop_tex) { glDeleteTextures(1, &s_crop_tex); s_crop_tex = 0; }
}

void QrApplySettings() { s_cam_gen++; s_ser_gen++; }

void QrManualTrigger() { DoTrigger(u8"버튼", true); }

void QrDiTrigger() { s_di_trig_req = true; }

bool QrIsOk() { return s_qr_ok.load(); }

void QrRenderPanel() {
    UpdateTexture();
    UpdateCropTexture();

    int state; double trig, res_t; std::string text, src, crop_text, crop_time; int n_ok, n_ng;
    {
        std::lock_guard<std::mutex> lk(s_state_mtx);
        state = s_state; trig = s_trigger_t; res_t = s_result_t; text = s_last_text; src = s_trigger_src;
        n_ok = s_count_ok; n_ng = s_count_ng;
        crop_text = s_crop_text; crop_time = s_crop_time;
    }
    std::string cam_status;
    { std::lock_guard<std::mutex> lk(s_frame_mtx); cam_status = s_cam_status; }

    ImGui::Text(u8"QR 판정 (TGLM 모터조립기)");
    ImGui::SameLine(); ImGui::TextDisabled("v" INSPECTOR_VERSION);

    // 화면에서 바로 바꾸는 카메라 옵션 (즉시 적용 + 저장)
    ImGui::SetNextItemWidth(260);
    int res = g_qr_cfg.res_idx;
    if (ImGui::Combo(u8"해상도", &res, kResName, kResCount)) {
        g_qr_cfg.res_idx = res; QrSaveSettings(); s_cam_gen++;
        AddLog("QR camera resolution -> %s", kResName[res]);
    }
    ImGui::SameLine();
    if (ImGui::Checkbox(u8"상하 반전", &g_qr_cfg.flip_v)) QrSaveSettings();
    // [v1.3.0] ROI 사용 / 편집 / 초기화
    ImGui::SameLine();
    {
        Roi r = GetRoi();
        bool on = r.on;
        if (ImGui::Checkbox(u8"ROI 사용", &on)) {
            r.on = on; SetRoi(r); QrSaveSettings();
            AddLog("QR ROI %s", on ? "ON" : "OFF");
        }
        ImGui::SameLine();
        bool editing = s_roi_edit.load();
        if (editing) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.95f, 0.75f, 0.10f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0, 0, 0, 1));
        }
        if (ImGui::Button(editing ? u8"ROI 편집 완료" : u8"ROI 편집")) s_roi_edit = !editing;
        if (editing) ImGui::PopStyleColor(2);
        ImGui::SameLine();
        if (ImGui::Button(u8"ROI 초기화")) {
            SetRoi({r.on, 0.0f, 0.0f, 1.0f, 1.0f}); QrSaveSettings();
            AddLog("QR ROI reset to full frame");
        }
    }
    char lbl[64]; snprintf(lbl, sizeof(lbl), "RS232 %s", g_qr_cfg.port);
    DrawLampSmall(lbl, s_ser_connected.load());
    ImGui::SameLine(); ImGui::Text("   %s", cam_status.c_str());
    if (!s_model_error.empty()) ImGui::TextColored(ImVec4(0.85f, 0.1f, 0.1f, 1.0f), "%s", s_model_error.c_str());

    // 화면 QR 트리거 버튼: 통신 없이 스캔 검증 (대기 중에는 비활성)
    ImGui::BeginDisabled(state == QR_WAITING);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.45f, 0.80f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.20f, 0.55f, 0.90f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.05f, 0.35f, 0.65f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 1, 1, 1));
    if (ImGui::Button(u8"QR 트리거", ImVec2(220, 60))) QrManualTrigger();
    ImGui::PopStyleColor(4);
    ImGui::EndDisabled();
    ImGui::SameLine(); ImGui::Text(u8"OK: %d   NG: %d", n_ok, n_ng);
    ImGui::SameLine();
    if (ImGui::Button(u8"카운트 초기화", ImVec2(180, 40))) { std::lock_guard<std::mutex> lk(s_state_mtx); s_count_ok = s_count_ng = 0; }

    // --- 판정 표시 박스 ---
    ImU32 bg; char big[96];
    switch (state) {
        case QR_WAITING: {
            double r = g_qr_cfg.timeout_s - (NowSec() - trig); if (r < 0) r = 0;
            snprintf(big, sizeof(big), u8"인식 중...  %.1f s", r); bg = IM_COL32(255, 200, 40, 255); break;
        }
        case QR_OK: snprintf(big, sizeof(big), u8"QR OK  (%.2f s)", res_t - trig); bg = IM_COL32(40, 180, 70, 255); break;
        case QR_NG: snprintf(big, sizeof(big), u8"QR NG  (인식 실패)"); bg = IM_COL32(220, 50, 50, 255); break;
        default:    snprintf(big, sizeof(big), u8"대기 (트리거 대기)"); bg = IM_COL32(170, 170, 170, 255); break;
    }
    {
        ImFont* bigf = ImGui::GetIO().Fonts->Fonts.Size > 1 ? ImGui::GetIO().Fonts->Fonts[1] : nullptr;
        if (bigf) ImGui::PushFont(bigf);
        float h = ImGui::GetTextLineHeight() * 1.6f;
        ImVec2 p = ImGui::GetCursorScreenPos(); float w = ImGui::GetContentRegionAvail().x;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), bg, 8.0f);
        ImVec2 ts = ImGui::CalcTextSize(big);
        dl->AddText(ImVec2(p.x + (w - ts.x) * 0.5f, p.y + (h - ts.y) * 0.5f), IM_COL32(255, 255, 255, 255), big);
        ImGui::Dummy(ImVec2(w, h));
        if (bigf) ImGui::PopFont();
    }
    // --- 카메라 영상 (왼쪽) | 마지막 인식 QR 확대 + 문자열 (오른쪽) ---
    float total_w = ImGui::GetContentRegionAvail().x;
    float spacing = ImGui::GetStyle().ItemSpacing.x;
    float avail_w = (total_w - spacing) * 0.62f;
    float side_w  = total_w - spacing - avail_w;
    float avail_h = ImGui::GetContentRegionAvail().y - 260.0f;   // 아래 기록 영역 확보
    if (avail_h < 120.0f) avail_h = 120.0f;
    float row_h = avail_h;   // 오른쪽 패널 높이 = 카메라 영역 높이
    if (s_tex && s_tex_w > 0) row_h = s_tex_h * (std::min)(avail_w / s_tex_w, avail_h / s_tex_h);
    else row_h = (std::min)(avail_h, avail_w * 0.75f);
    ImGui::BeginGroup();
    if (s_tex && s_tex_w > 0) {
        float sc = (std::min)(avail_w / s_tex_w, avail_h / s_tex_h);
        ImVec2 sz(s_tex_w * sc, s_tex_h * sc);
        ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::Image((ImTextureID)(intptr_t)s_tex, sz);
        bool roi_edit = s_roi_edit.load();
        if (roi_edit) {   // [v1.3.0] 영상 위에 마우스 입력 영역을 겹쳐 ROI 편집
            ImGui::SetCursorScreenPos(p);
            ImGui::InvisibleButton("##qr_roi", sz);
        }
        ImDrawList* dl = ImGui::GetWindowDrawList();
        for (auto& hit : s_tex_hits) {
            if (hit.pts.size() < 4) continue;
            ImVec2 q[4];
            for (int i = 0; i < 4; ++i) q[i] = ImVec2(p.x + hit.pts[i].x * sc, p.y + hit.pts[i].y * sc);
            dl->AddPolyline(q, 4, IM_COL32(0, 230, 118, 255), ImDrawFlags_Closed, 3.0f);
            std::string lab = hit.text.size() > 40 ? hit.text.substr(0, 39) + "..." : hit.text;
            float mx = (std::min)((std::min)(q[0].x, q[1].x), (std::min)(q[2].x, q[3].x));
            float my = (std::min)((std::min)(q[0].y, q[1].y), (std::min)(q[2].y, q[3].y)) - ImGui::GetTextLineHeight() - 4;
            if (my < p.y) my = p.y;
            ImVec2 ts = ImGui::CalcTextSize(lab.c_str());
            dl->AddRectFilled(ImVec2(mx - 3, my - 1), ImVec2(mx + ts.x + 3, my + ts.y + 1), IM_COL32(0, 230, 118, 255));
            dl->AddText(ImVec2(mx, my), IM_COL32(0, 0, 0, 255), lab.c_str());
        }
        if (roi_edit) RoiEditor(p, sz);
    } else {
        ImVec2 p = ImGui::GetCursorScreenPos();
        float h = (std::min)(avail_h, avail_w * 0.75f);
        ImGui::GetWindowDrawList()->AddRectFilled(p, ImVec2(p.x + avail_w, p.y + h), IM_COL32(32, 32, 32, 255));
        ImGui::GetWindowDrawList()->AddText(ImVec2(p.x + 20, p.y + 20), IM_COL32(190, 190, 190, 255), cam_status.c_str());
        ImGui::Dummy(ImVec2(avail_w, h));
    }
    ImGui::EndGroup();

    ImGui::SameLine();
    ImGui::BeginChild("QrZoom", ImVec2(side_w, row_h), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::Text(u8"마지막 인식 QR%s%s", crop_time.empty() ? "" : "  ", crop_time.c_str());
        ImFont* bigf = ImGui::GetIO().Fonts->Fonts.Size > 1 ? ImGui::GetIO().Fonts->Fonts[1] : nullptr;
        // 문자열 영역 높이를 먼저 계산해서 이미지가 그만큼 남기고 커지게 한다
        float zw = ImGui::GetContentRegionAvail().x;
        const char* disp = crop_text.empty() ? "-" : crop_text.c_str();
        if (bigf) ImGui::PushFont(bigf);
        float text_h = ImGui::CalcTextSize(disp, nullptr, false, zw).y;
        if (bigf) ImGui::PopFont();
        float img_h = ImGui::GetContentRegionAvail().y - text_h - ImGui::GetStyle().ItemSpacing.y * 2;
        if (img_h < 40.0f) img_h = 40.0f;

        ImVec2 p = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        if (s_crop_tex && s_crop_w > 0) {
            float sc = (std::min)(zw / s_crop_w, img_h / s_crop_h);
            ImVec2 sz(s_crop_w * sc, s_crop_h * sc);
            dl->AddRectFilled(p, ImVec2(p.x + zw, p.y + img_h), IM_COL32(32, 32, 32, 255));
            ImGui::SetCursorScreenPos(ImVec2(p.x + (zw - sz.x) * 0.5f, p.y + (img_h - sz.y) * 0.5f));
            ImGui::Image((ImTextureID)(intptr_t)s_crop_tex, sz);
        } else {
            dl->AddRectFilled(p, ImVec2(p.x + zw, p.y + img_h), IM_COL32(32, 32, 32, 255));
            dl->AddText(ImVec2(p.x + 12, p.y + 12), IM_COL32(190, 190, 190, 255), u8"트리거 인식 결과 없음");
        }
        ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + img_h + ImGui::GetStyle().ItemSpacing.y));
        if (bigf) ImGui::PushFont(bigf);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + zw);
        ImGui::TextUnformatted(disp);
        ImGui::PopTextWrapPos();
        if (bigf) ImGui::PopFont();
    }
    ImGui::EndChild();

    // --- 기록 ---
    ImGui::Text(u8"QR 판정 기록");
    if (ImGui::BeginTable("QrHist", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2(0, -1))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(u8"시간", ImGuiTableColumnFlags_WidthFixed, 140);
        ImGui::TableSetupColumn(u8"판정", ImGuiTableColumnFlags_WidthFixed, 70);
        ImGui::TableSetupColumn(u8"구분", ImGuiTableColumnFlags_WidthFixed, 90);
        ImGui::TableSetupColumn(u8"내용", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableHeadersRow();
        std::lock_guard<std::mutex> lk(s_state_mtx);
        for (auto& h : s_hist) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.time.c_str());
            ImGui::TableNextColumn();
            ImGui::TextColored(h.result == "OK" ? ImVec4(0.1f, 0.6f, 0.2f, 1) : ImVec4(0.85f, 0.1f, 0.1f, 1), "%s", h.result.c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.source.c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.text.c_str());
        }
        ImGui::EndTable();
    }
}

namespace { QrSettings s_edit; bool s_edit_init = false; }   // 설정 창에서 편집 중인 값

void QrRenderSettings() {
    // 편집만 한다. 저장은 설정 창 맨 아래 [설정 저장 및 적용] 버튼 -> QrSaveEditedSettings()
    QrSettings& edit = s_edit;
    if (!s_edit_init || ImGui::IsWindowAppearing()) { edit = g_qr_cfg; s_edit_init = true; }
    ImGui::Text(u8"QR 리더 설정 (rated와 독립)");
    ImGui::InputInt(u8"QR 카메라 번호", &edit.cam_index);
    if (edit.cam_index < 0) edit.cam_index = 0;
    ImGui::Combo(u8"카메라 해상도", &edit.res_idx, kResName, kResCount);
    ImGui::Checkbox(u8"카메라 영상 상하 반전", &edit.flip_v);
    ImGui::InputText(u8"QR 시리얼 포트", edit.port, sizeof(edit.port));
    ImGui::InputInt(u8"QR 보드레이트", &edit.baud);
    ImGui::InputFloat(u8"QR 인식 대기시간(s)", &edit.timeout_s, 0.5f, 1.0f, "%.1f");
    if (edit.timeout_s < 0.1f) edit.timeout_s = 0.1f;
    ImGui::Checkbox(u8"트리거 없을 때도 실시간 인식 표시", &edit.live_detect);
    ImGui::Checkbox(u8"화면 [QR 트리거] 버튼 결과도 RS232 송신", &edit.manual_send);
}

void QrSaveEditedSettings() {
    if (!s_edit_init) return;
    QrSettings& edit = s_edit;
    bool cam_changed = edit.cam_index != g_qr_cfg.cam_index || edit.res_idx != g_qr_cfg.res_idx;
    bool ser_changed = strcmp(edit.port, g_qr_cfg.port) != 0 || edit.baud != g_qr_cfg.baud;
    // [v1.3.0] ROI 는 QR 화면에서 직접 편집하므로 설정 창 편집본(창 열 때 복사)으로 덮어쓰지 않는다
    edit.roi_on = g_qr_cfg.roi_on; edit.roi_x = g_qr_cfg.roi_x; edit.roi_y = g_qr_cfg.roi_y;
    edit.roi_w = g_qr_cfg.roi_w; edit.roi_h = g_qr_cfg.roi_h;
    { std::lock_guard<std::mutex> lk(s_roi_mtx); g_qr_cfg = edit; }
    QrSaveSettings();
    if (cam_changed) s_cam_gen++;
    if (ser_changed) s_ser_gen++;
    AddLog("QR settings saved: cam=%d res=%s port=%s baud=%d timeout=%.1f", g_qr_cfg.cam_index,
           kResName[g_qr_cfg.res_idx], g_qr_cfg.port, g_qr_cfg.baud, g_qr_cfg.timeout_s);
}
