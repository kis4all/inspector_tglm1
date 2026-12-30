#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmsystem.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"
#include "xlsxwriter.h"
#include "qr_module.h"   // [inspector] QR 판정 모듈
#include "version.h"     // [inspector] 프로그램 버전
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <thread>
#include <atomic>
#include <vector>
#include <string>
#include <algorithm>
#include <direct.h> 
#include <fstream>  
#include <cmath>    
#include <mutex>
#include <sstream>

#include <GLFW/glfw3.h>

#pragma comment(linker, "/subsystem:windows /ENTRY:mainCRTStartup")
#pragma comment(lib, "winmm.lib")

// SOEM headers
#include "soem/soem.h"
#include "soem/ec_type.h"

// --- EtherCAT Definitions ---
#define OD_CONTROLWORD        0x6040
#define OD_STATUSWORD         0x6041
#define OD_MODES_OF_OPERATION 0x6060
#define OD_TARGET_TORQUE      0x6071
#define OD_TARGET_VELOCITY    0x60FF
#define OD_TORQUE_SLOPE       0x6087
#define OD_VELOCITY_ACTUAL_VALUE 0x606C
#define OD_TORQUE_ACTUAL_VALUE 0x6077
#define OD_DIGITAL_INPUTS     0x60FD
#define OD_DIGITAL_OUTPUTS    0x60FE

#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_ENABLE_OPERATION   0x000F
#define MODE_PROFILE_TORQUE   0x04

typedef struct {
   ecx_contextt context;
   char *iface;
   uint8 group;
   int roundtrip_time;
   uint8 map[4096];
   int slave_count;
   time_t start_time;
} Fieldbus;

// --- Global Shared Data ---
std::atomic<int> g_actual_rpm(0);
std::atomic<bool> g_ethercat_running(false);
std::atomic<bool> g_ethercat_connected(false);
std::atomic<bool> g_ethercat_reconnecting(false);
std::atomic<bool> g_show_reconnect_alarm(false);
std::atomic<bool> g_motor_active(false);
std::atomic<int> g_final_rpm(0);
std::atomic<uint32_t> g_di_status(0);
std::atomic<uint32_t> g_do_status(0);

std::atomic<float> g_actual_current(0.0f);
std::atomic<float> g_final_current(0.0f);
std::atomic<bool> g_ser_connected(false);
std::atomic<bool> g_ser_error(false);
std::atomic<bool> g_curr_sim_mode(false); 

std::atomic<bool> g_manual_start_trigger(false);
std::atomic<bool> g_manual_stop_trigger(false);

char g_ser_port[32] = "COM3";
std::atomic<int> g_ser_baud(9600);

// [v1.2.0] 기본값 = 현장 설정값 (bin\data\settings.txt, 2026-11-19 기준)
std::atomic<int> g_rpm_upper_limit(2960);
std::atomic<int> g_rpm_lower_limit(1350);
std::atomic<float> g_curr_upper_limit(5.0f);
std::atomic<float> g_curr_lower_limit(0.1f);
std::atomic<float> g_measure_delay_time(0.4f);
std::atomic<float> g_measure_time(1.2f);
std::atomic<float> g_stop_delay_time(0.1f);
std::atomic<float> g_rpm_calibration(1.0f);
std::atomic<float> g_curr_calibration(1.0f);
std::atomic<int> g_judgment_result(0);    

std::atomic<int> g_shared_target_torque_x10(-100);   // -10.0%
char g_ifname[256] = {0};

std::atomic<int> g_di_offset(14);
std::atomic<int> g_do_offset(8); 
std::atomic<int> g_va_offset(2); 

// --- Log System ---
std::vector<std::string> g_log_buffer;
std::mutex g_log_mutex;
bool g_show_log_window = false;

void AddLog(const char* fmt, ...) {
    char buf[1024];
    va_list args; va_start(args, fmt); vsnprintf(buf, sizeof(buf), fmt, args); va_end(args);
    std::lock_guard<std::mutex> lock(g_log_mutex);
    time_t now = time(NULL); struct tm* tm_info = localtime(&now); char time_buf[20];
    strftime(time_buf, sizeof(time_buf), "%H:%M:%S", tm_info);
    std::string log_entry = "[" + std::string(time_buf) + "] " + std::string(buf);
    g_log_buffer.push_back(log_entry);
    if (g_log_buffer.size() > 1000) g_log_buffer.erase(g_log_buffer.begin());
    _mkdir("logs"); std::ofstream log_file("logs/app_log.txt", std::ios::app);
    if (log_file.is_open()) { log_file << log_entry << std::endl; log_file.close(); }
}

// --- Persistence & History ---
struct StopEventData { 
    int index; float rpm; float current; bool current_valid; 
    std::string timestamp; std::string judgment; std::string date; 
};
std::vector<StopEventData> g_stop_history;
std::mutex g_history_mutex;

struct AdapterInfo { std::string name; std::string desc; };
std::vector<AdapterInfo> g_adapters;

std::atomic<bool> g_excel_exporting(false);

void AppendToCSV(const StopEventData& d) {
    _mkdir("data"); 
    char filename[64]; sprintf(filename, "data/%s.csv", d.date.c_str());
    std::ofstream ofs(filename, std::ios::app);
    if (ofs.is_open()) {
        ofs << d.index << "," << d.rpm << "," << d.current << "," << (d.current_valid?1:0) << "," << d.timestamp << "," << d.judgment << "," << d.date << "\n";
    }
    // Also update backup
    std::ofstream b_ofs("data/history_backup.csv", std::ios::app);
    if (b_ofs.is_open()) {
        b_ofs << d.index << "," << d.rpm << "," << d.current << "," << (d.current_valid?1:0) << "," << d.timestamp << "," << d.judgment << "," << d.date << "\n";
    }
}

void ConvertCSVToExcel(const std::string& csv_path) {
    std::string xlsx_path = csv_path;
    size_t lastdot = xlsx_path.find_last_of(".");
    if (lastdot != std::string::npos) xlsx_path = xlsx_path.substr(0, lastdot);
    xlsx_path += ".xlsx";

    std::ifstream ifs(csv_path);
    if (!ifs.is_open()) return;

    lxw_workbook *wb = workbook_new(xlsx_path.c_str());
    if (!wb) return;
    lxw_worksheet *ws = workbook_add_worksheet(wb, NULL);
    lxw_format *header_fmt = workbook_add_format(wb); format_set_bold(header_fmt);
    worksheet_write_string(ws, 0, 0, u8"번호", header_fmt); worksheet_write_string(ws, 0, 1, u8"RPM", header_fmt); worksheet_write_string(ws, 0, 2, u8"전류(A)", header_fmt); worksheet_write_string(ws, 0, 3, u8"측정시간", header_fmt); worksheet_write_string(ws, 0, 4, u8"판정", header_fmt);

    std::string line; int row = 1;
    while (std::getline(ifs, line)) {
        std::stringstream ss(line); std::string item;
        try {
            if (!std::getline(ss, item, ',')) continue; // index
            worksheet_write_number(ws, row, 0, (double)row, NULL);
            if (!std::getline(ss, item, ',')) continue; // rpm
            worksheet_write_number(ws, row, 1, std::stof(item), NULL);
            if (!std::getline(ss, item, ',')) continue; // current
            float c = std::stof(item);
            if (!std::getline(ss, item, ',')) continue; // valid
            if (item == "1") worksheet_write_number(ws, row, 2, (double)(c < 0.0f ? 0.0f : c), NULL);
            else worksheet_write_string(ws, row, 2, "0.000", NULL);
            if (!std::getline(ss, item, ',')) continue; // timestamp
            worksheet_write_string(ws, row, 3, item.c_str(), NULL);
            if (!std::getline(ss, item, ',')) continue; // judgment
            worksheet_write_string(ws, row, 4, item.c_str(), NULL);
            row++;
        } catch(...) { continue; }
    }
    workbook_close(wb);
}

void ExportAllToExcelAsync() {
    if (g_excel_exporting.exchange(true)) return;
    std::thread([]() {
        AddLog("Starting Excel Export...");
        WIN32_FIND_DATAA findData;
        HANDLE hFind = FindFirstFileA("data/*.csv", &findData);
        if (hFind != INVALID_HANDLE_VALUE) {
            do {
                if (!(findData.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
                    std::string csv_path = "data/" + std::string(findData.cFileName);
                    AddLog("Converting %s to Excel...", findData.cFileName);
                    ConvertCSVToExcel(csv_path);
                }
            } while (FindNextFileA(hFind, &findData));
            FindClose(hFind);
        }
        AddLog("Excel Export Finished.");
        g_excel_exporting.store(false);
    }).detach();
}

void LoadHistoryFromCSV() {
    std::ifstream ifs("data/history_backup.csv");
    if (ifs.is_open()) {
        std::lock_guard<std::mutex> lock(g_history_mutex);
        g_stop_history.clear(); std::string line;
        while (std::getline(ifs, line)) {
            try {
                std::stringstream ss(line); std::string item; StopEventData d;
                if (!std::getline(ss, item, ',')) continue; d.index = std::stoi(item);
                if (!std::getline(ss, item, ',')) continue; d.rpm = std::stof(item);
                if (!std::getline(ss, item, ',')) continue; d.current = std::stof(item);
                if (!std::getline(ss, item, ',')) continue; d.current_valid = (item == "1");
                if (!std::getline(ss, item, ',')) continue; d.timestamp = item;
                if (!std::getline(ss, item, ',')) continue; d.judgment = item;
                if (!std::getline(ss, item, ',')) d.date = "---"; else d.date = item;
                g_stop_history.push_back(d);
            } catch (...) { continue; }
        }
    }
}

// --- Serial Thread ---
HANDLE hSerial = INVALID_HANDLE_VALUE;
std::atomic<bool> g_serial_running(false);

bool OpenSerial() {
    if (hSerial != INVALID_HANDLE_VALUE) CloseHandle(hSerial);
    char portPath[64]; sprintf(portPath, "\\\\.\\%s", g_ser_port); hSerial = CreateFileA(portPath, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (hSerial == INVALID_HANDLE_VALUE) return false;
    DCB dcb = {0}; dcb.DCBlength = sizeof(dcb); if (!GetCommState(hSerial, &dcb)) { CloseHandle(hSerial); return false; }
    dcb.BaudRate = g_ser_baud.load(); dcb.ByteSize = 8; dcb.StopBits = ONESTOPBIT; dcb.Parity = NOPARITY;
    if (!SetCommState(hSerial, &dcb)) { CloseHandle(hSerial); return false; }
    COMMTIMEOUTS to = {0}; to.ReadIntervalTimeout = 50; to.ReadTotalTimeoutConstant = 100; to.ReadTotalTimeoutMultiplier = 10; SetCommTimeouts(hSerial, &to);
    return true;
}

void serial_thread_func() {
    g_serial_running = true;
    while (g_serial_running) {
        if (g_curr_sim_mode.load()) {
            g_actual_current.store((3.0f + (float)rand() / ((float)RAND_MAX / 1.0f)) * g_curr_calibration.load());
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        if (hSerial == INVALID_HANDLE_VALUE) {
            g_ser_connected = false;
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }
        g_ser_connected = true;
        unsigned char cmd[] = {0x01, 0x03, 0x00, 0x32, 0x00, 0x02, 0x65, 0xC4}; DWORD w, r;
        if (WriteFile(hSerial, cmd, sizeof(cmd), &w, NULL)) {
            unsigned char res[32] = {0}; 
            if (ReadFile(hSerial, res, 9, &r, NULL) && r >= 7) {
                unsigned int raw = (res[3] << 24) | (res[4] << 16) | (res[5] << 8) | res[6]; 
                float c = (float)raw / 10000.0f;
                g_actual_current.store(c * g_curr_calibration.load());
                g_ser_error.store(false);
            } else {
                g_ser_error.store(true);
            }
        } else {
            g_ser_error.store(true);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

// --- Persistence ---
bool SaveSettings(double t, int lr, int ur, float lc, float uc, float d1, float d2, float d3, float rc, float cc, bool s, const char* p, int b, int odi, int odo, int ova) {
    _mkdir("data"); std::ofstream ofs("data/settings.txt");
    if (!ofs.is_open()) return false;
    ofs << t << "\n" << lr << "\n" << ur << "\n" << lc << "\n" << uc << "\n" << d1 << "\n" << d2 << "\n" << d3 << "\n" << rc << "\n" << cc << "\n" << (s?1:0) << "\n" << p << "\n" << b << "\n" << odi << "\n" << odo << "\n" << ova << "\n";
    ofs.close();
    return !ofs.fail();
}
bool LoadSettings(double &t, int &lr, int &ur, float &lc, float &uc, float &d1, float &d2, float &d3, float &rc, float &cc, bool &s, char* p, int &b, int &odi, int &odo, int &ova) {
    std::ifstream ifs("data/settings.txt");
    if (ifs.is_open()) {
        ifs >> t >> lr >> ur >> lc >> uc >> d1 >> d2 >> d3 >> rc >> cc; int sv = 0; if (ifs >> sv) s = (sv == 1);
        std::string ps; if (ifs >> ps) strcpy(p, ps.c_str()); if (!(ifs >> b)) b = 9600;
        if (!(ifs >> odi)) odi = 14; if (!(ifs >> odo)) odo = 8; if (!(ifs >> ova)) ova = 2; return true;
    }
    return false;
}

int find_pdo_offset(ecx_contextt *ctx, uint16 slave, uint16 sm_idx, uint16 target_idx, uint8 target_sub) {
    uint8 num_pdos = 0; int size = sizeof(num_pdos);
    if (ecx_SDOread(ctx, slave, sm_idx, 0, FALSE, &size, &num_pdos, EC_TIMEOUTRXM) <= 0) return -1;
    int bit_offset = 0;
    for (uint8 i = 1; i <= num_pdos; i++) {
        uint16 pdo_idx = 0; size = sizeof(pdo_idx);
        if (ecx_SDOread(ctx, slave, sm_idx, i, FALSE, &size, &pdo_idx, EC_TIMEOUTRXM) <= 0) continue;
        uint8 num_entries = 0; size = sizeof(num_entries);
        if (ecx_SDOread(ctx, slave, pdo_idx, 0, FALSE, &size, &num_entries, EC_TIMEOUTRXM) <= 0) continue;
        for (uint8 j = 1; j <= num_entries; j++) {
            uint32 entry = 0; size = sizeof(entry);
            if (ecx_SDOread(ctx, slave, pdo_idx, j, FALSE, &size, &entry, EC_TIMEOUTRXM) <= 0) continue;
            uint16 idx = (uint16)(entry >> 16); uint8 sub = (uint8)((entry >> 8) & 0xFF); uint8 len = (uint8)(entry & 0xFF);
            if (idx == target_idx && (target_sub == 0 || sub == target_sub)) return bit_offset / 8;
            bit_offset += len;
        }
    }
    return -1;
}

static int fieldbus_roundtrip(Fieldbus *fb) {
   ecx_contextt *ctx = &fb->context; ec_timet start, end, diff; int wkc;
   start = osal_current_time(); ecx_send_processdata(ctx); wkc = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
   end = osal_current_time(); osal_time_diff(&start, &end, &diff);
   fb->roundtrip_time = (int)(diff.tv_sec * 1000000 + diff.tv_nsec / 1000); return wkc;
}

// [v1.3.2] 토크 제어 시 속도 제한 확인/보정 (L7NH 0x230D 속도 제한 방식, 0x230E 토크 제어 시 속도 제한값 [rpm])
//   0x230E 가 낮으면(예: 1000rpm) 토크를 올려도 서보 단독으로도 그 속도에서 멈춤 -> 4000rpm 으로 변경
//   RAM 에만 쓰고 EEPROM 저장(0x1010)은 하지 않으므로 연결할 때마다 다시 확인한다 (0x2201 과 같은 방식)
#define TORQUE_MODE_SPEED_LIMIT_RPM 4000
static void check_torque_mode_speed_limit(ecx_contextt *ctx, int slave) {
    uint16 sel = 0, lim = 0; int sz;
    sz = sizeof(sel); int r_sel = ecx_SDOread(ctx, slave, 0x230D, 0, FALSE, &sz, &sel, EC_TIMEOUTRXM);
    sz = sizeof(lim); int r_lim = ecx_SDOread(ctx, slave, 0x230E, 0, FALSE, &sz, &lim, EC_TIMEOUTRXM);
    uint32 max_motor = 0, max_prof = 0; uint16 tq_max = 0, tq_pos = 0, tq_neg = 0;
    sz = sizeof(max_motor); int r_mm = ecx_SDOread(ctx, slave, 0x6080, 0, FALSE, &sz, &max_motor, EC_TIMEOUTRXM);
    sz = sizeof(max_prof);  int r_mp = ecx_SDOread(ctx, slave, 0x607F, 0, FALSE, &sz, &max_prof, EC_TIMEOUTRXM);
    sz = sizeof(tq_max);    int r_tm = ecx_SDOread(ctx, slave, 0x6072, 0, FALSE, &sz, &tq_max, EC_TIMEOUTRXM);
    sz = sizeof(tq_pos);    int r_tp = ecx_SDOread(ctx, slave, 0x60E0, 0, FALSE, &sz, &tq_pos, EC_TIMEOUTRXM);
    sz = sizeof(tq_neg);    int r_tn = ecx_SDOread(ctx, slave, 0x60E1, 0, FALSE, &sz, &tq_neg, EC_TIMEOUTRXM);
    AddLog("Drive %d speed limit: 0x230D(select)=%s%u, 0x230E(limit)=%s%u rpm, 0x6080(max motor)=%s%u, 0x607F(max profile)=%s%u",
           slave, r_sel > 0 ? "" : "?", sel, r_lim > 0 ? "" : "?", lim, r_mm > 0 ? "" : "?", max_motor, r_mp > 0 ? "" : "?", max_prof);
    AddLog("Drive %d torque limit: 0x6072(max)=%s%.1f%%, 0x60E0(+)=%s%.1f%%, 0x60E1(-)=%s%.1f%%",
           slave, r_tm > 0 ? "" : "?", tq_max / 10.0, r_tp > 0 ? "" : "?", tq_pos / 10.0, r_tn > 0 ? "" : "?", tq_neg / 10.0);
    if (r_lim <= 0) { AddLog("Drive %d 0x230E read FAILED - check speed limit at torque control on the drive", slave); return; }
    if (lim < TORQUE_MODE_SPEED_LIMIT_RPM) {
        uint16 nv = TORQUE_MODE_SPEED_LIMIT_RPM;
        if (ecx_SDOwrite(ctx, slave, 0x230E, 0, FALSE, sizeof(nv), &nv, EC_TIMEOUTRXM) > 0) {
            uint16 rb = 0; sz = sizeof(rb); ecx_SDOread(ctx, slave, 0x230E, 0, FALSE, &sz, &rb, EC_TIMEOUTRXM);
            AddLog("Drive %d 0x230E speed limit %u -> %u rpm (read back %u)", slave, lim, nv, rb);
        } else {
            AddLog("Drive %d 0x230E write %u FAILED - set speed limit at torque control on the drive", slave, nv);
        }
    }
    if (r_sel > 0 && sel != 0)
        AddLog("Drive %d note: 0x230D=%u (speed limit is not by 0x230E) - check drive manual", slave, sel);
}

void ethercat_thread_func() {
    Fieldbus fb; memset(&fb, 0, sizeof(fb)); fb.iface = g_ifname; ecx_contextt *ctx = &fb.context;
    
    while (g_ethercat_running) {
        g_ethercat_connected = false;
        g_ethercat_reconnecting = true;
        AddLog("Attempting EtherCAT connection on %s...", fb.iface);

        if (!ecx_init(ctx, fb.iface)) { AddLog("ecx_init failed."); std::this_thread::sleep_for(std::chrono::seconds(2)); continue; }
        if (ecx_config_init(ctx) <= 0) { AddLog("ecx_config_init failed."); ecx_close(ctx); std::this_thread::sleep_for(std::chrono::seconds(2)); continue; }
        fb.slave_count = ctx->slavecount;

        // [v1.3.3] ecx_config_init 은 PRE_OP 를 요청만 하고 기다리지 않는다 -> PRE_OP 도달 확인 후 SDO 사용
        //   (이전: INIT 상태에서 SDO 를 보내 PDO 오프셋 읽기가 항상 실패, 저장된 오프셋으로 동작)
        if (ecx_statecheck(ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE) != EC_STATE_PRE_OP) {
            ecx_readstate(ctx);
            AddLog("PRE_OP not reached (state=0x%02X AL=0x%04X %s)", ctx->slavelist[1].state, ctx->slavelist[1].ALstatuscode, ec_ALstatuscode2string(ctx->slavelist[1].ALstatuscode));
            ecx_close(ctx); std::this_thread::sleep_for(std::chrono::seconds(2)); continue;
        }
        ecx_readstate(ctx);   // 슬레이브별 state 갱신 (SOEM 메일박스(SDO)는 slavelist[i].state >= PRE_OP 일 때만 송신)
        int off_di = find_pdo_offset(ctx, 1, 0x1C13, 0x60FD, 0); if (off_di >= 0) g_di_offset.store(off_di);
        int off_va = find_pdo_offset(ctx, 1, 0x1C13, 0x606C, 0); if (off_va >= 0) g_va_offset.store(off_va);
        int off_do = find_pdo_offset(ctx, 1, 0x1C12, 0x60FE, 1); if (off_do >= 0) g_do_offset.store(off_do);
        AddLog("PDO offsets: DI=%d%s VA=%d%s DO=%d%s", g_di_offset.load(), off_di >= 0 ? "" : "(saved)",
               g_va_offset.load(), off_va >= 0 ? "" : "(saved)", g_do_offset.load(), off_do >= 0 ? "" : "(saved)");

        // [v1.3.3] 드라이브 SDO 설정은 PRE_OP 에서 (프로세스 데이터 전이라 SM watchdog(100ms) 영향 없음)
        //   이전: OP 진입 후 프로세스 데이터 없이 SDO 를 연속으로 보내 watchdog 위험
        for (int i = 1; i <= fb.slave_count; i++) {
            int8 m = MODE_PROFILE_TORQUE; ecx_SDOwrite(ctx, i, OD_MODES_OF_OPERATION, 0, FALSE, sizeof(m), &m, EC_TIMEOUTRXM);
            int32 v = 4000000; ecx_SDOwrite(ctx, i, OD_TARGET_VELOCITY, 0, FALSE, sizeof(v), &v, EC_TIMEOUTRXM);
            uint32 s = 1000; ecx_SDOwrite(ctx, i, OD_TORQUE_SLOPE, 0, FALSE, sizeof(s), &s, EC_TIMEOUTRXM);
            check_torque_mode_speed_limit(ctx, i);   // [v1.3.2]
            // [v1.2.0] DI2 를 User 입력(QR검사 기동)으로 사용 -> 0x2201 기능이 할당돼 있으면 "할당하지 않음"으로 변경
            //   (공장 초기값 0x0002 = NOT 역방향 리미트. 그대로 두면 DI2 ON 시 역방향(음수 토크) 정지 + 0x60FD bit0 ON)
            //   RAM 에만 쓰고 EEPROM 저장(0x1010)은 하지 않으므로 연결할 때마다 다시 확인한다
            uint16 di1_cfg = 0, di2_cfg = 0; int sz = sizeof(uint16);
            ecx_SDOread(ctx, i, 0x2200, 0, FALSE, &sz, &di1_cfg, EC_TIMEOUTRXM); sz = sizeof(uint16);
            if (ecx_SDOread(ctx, i, 0x2201, 0, FALSE, &sz, &di2_cfg, EC_TIMEOUTRXM) > 0) {
                AddLog("Drive %d DI config: 0x2200(DI1)=0x%04X, 0x2201(DI2)=0x%04X", i, di1_cfg, di2_cfg);
                if ((di2_cfg & 0x00FF) != 0) {
                    uint16 nv = (uint16)(di2_cfg & 0xFF00);
                    if (ecx_SDOwrite(ctx, i, 0x2201, 0, FALSE, sizeof(nv), &nv, EC_TIMEOUTRXM) > 0)
                        AddLog("Drive %d 0x2201(DI2) 0x%04X -> 0x%04X (unassigned, user input for QR start)", i, di2_cfg, nv);
                    else
                        AddLog("Drive %d 0x2201(DI2) write FAILED - set DI2 to 'not assigned' on the drive", i);
                }
            } else AddLog("Drive %d 0x2201(DI2) read failed", i);
        }

        ecx_config_map_group(ctx, fb.map, fb.group); ecx_configdc(ctx);
        if (ecx_statecheck(ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4) != EC_STATE_SAFE_OP) {
            ecx_readstate(ctx);
            AddLog("SAFE_OP not reached (state=0x%02X AL=0x%04X %s)", ctx->slavelist[1].state, ctx->slavelist[1].ALstatuscode, ec_ALstatuscode2string(ctx->slavelist[1].ALstatuscode));
            ecx_close(ctx); std::this_thread::sleep_for(std::chrono::seconds(2)); continue;
        }

        // [v1.3.3] OP 요청 전에 출력(0 = 서보 OFF, 토크 0)을 먼저 보내고, OP 대기 중에도 5ms 간격으로 계속 송신
        //   이전: 출력 없이 OP 요청 후 송신 없이 최대 200ms 대기 -> 드라이브 SM watchdog(100ms) 만료,
        //         AL 0x001B (Sync manager watchdog) 로 OP 거부 (2026-12-30 연결 불가 원인)
        {
            ec_groupt *g0 = ctx->grouplist + fb.group;
            if (g0->outputs && g0->Obytes) memset(g0->outputs, 0, g0->Obytes);
        }
        for (int i = 0; i < 20; ++i) { fieldbus_roundtrip(&fb); osal_usleep(5000); }
        ctx->slavelist[0].state = EC_STATE_OPERATIONAL; ecx_writestate(ctx, 0);

        bool op_ok = false; int op_cycles = 0;
        for (; op_cycles < 400; ++op_cycles) {   // 최대 약 2~3초
            fieldbus_roundtrip(&fb);
            if (ecx_statecheck(ctx, 0, EC_STATE_OPERATIONAL, 2000) == EC_STATE_OPERATIONAL) { op_ok = true; break; }
            osal_usleep(3000);
        }

        if (op_ok) {
            g_ethercat_connected = true; g_ethercat_reconnecting = false; g_show_reconnect_alarm = false;
            AddLog("EtherCAT Operational. (%d cycles)", op_cycles);
            ec_groupt *grp = ctx->grouplist + fb.group;
            if (grp->Obytes >= 12) {
                uint16 *cw = (uint16*)(grp->outputs); *cw = CW_SHUTDOWN; fieldbus_roundtrip(&fb); osal_usleep(30000);
                *cw = CW_SWITCH_ON; fieldbus_roundtrip(&fb); osal_usleep(30000);
                *cw = CW_ENABLE_OPERATION; fieldbus_roundtrip(&fb); osal_usleep(30000);
            }
        } else {
            ecx_readstate(ctx);
            AddLog("Failed to reach OPERATIONAL state. (state=0x%02X AL=0x%04X %s)", ctx->slavelist[1].state,
                   ctx->slavelist[1].ALstatuscode, ec_ALstatuscode2string(ctx->slavelist[1].ALstatuscode));
            ctx->slavelist[0].state = EC_STATE_INIT; ecx_writestate(ctx, 0);
            ecx_close(ctx); std::this_thread::sleep_for(std::chrono::seconds(2)); continue;
        }
        
        ec_groupt *grp = ctx->grouplist + fb.group; uint32_t prev_di = 0; bool auto_s = false; int auto_timer = 0;
        bool measurement_done = false; int peak_rpm = 0; float peak_current = 0.0f;
        int wkc_err_count = 0;

        while (g_ethercat_running) {
            int wkc = fieldbus_roundtrip(&fb);
            int expected_wkc = grp->outputsWKC * 2 + grp->inputsWKC;
            
            if (wkc < expected_wkc) {
                wkc_err_count++;
                if (wkc_err_count > 10) { // Allow up to 10 consecutive failures (approx 200ms)
                    AddLog("EtherCAT WKC Critical Error! (WKC=%d, Count=%d)", wkc, wkc_err_count);
                    g_ethercat_connected = false; g_show_reconnect_alarm = true; break;
                }
            } else {
                wkc_err_count = 0; // Reset count on success
            }

            if (grp->Obytes >= 12 && grp->Ibytes >= 12) {
                uint16 *cw = (uint16*)(grp->outputs); int16 *tt = (int16*)(grp->outputs + 6);
                uint32 *do_ptr = (uint32*)(grp->outputs + g_do_offset.load()); 
                int32 *va = (int32*)(grp->inputs + g_va_offset.load()); 
                uint32 *di = (uint32*)(grp->inputs + g_di_offset.load()); 
                uint32_t di_v = *di; g_di_status.store(di_v);
                // [v1.2.0] DI1(0x60FD bit16) = 정격검사 기동, DI2(bit17) = QR검사 기동
                //   (이전의 bit0(NOT) 기동 조건은 제거: DI2 가 NOT 으로 할당된 경우 정격검사가 같이 기동되는 것 방지)
                bool start_sig = (di_v & 0x00010000) != 0;
                bool prev_sig = (prev_di & 0x00010000) != 0;
                bool qr_sig = (di_v & 0x00020000) != 0;
                bool prev_qr_sig = (prev_di & 0x00020000) != 0;
                if (qr_sig && !prev_qr_sig) QrDiTrigger();

                if (!g_motor_active.load() && ((start_sig && !prev_sig) || g_manual_start_trigger.exchange(false))) { 
                    g_motor_active.store(true); g_judgment_result.store(0); auto_s = true; auto_timer = 0; measurement_done = false; peak_rpm = 0; peak_current = 0.0f;
                }
                prev_di = di_v; bool stop_req = g_manual_stop_trigger.exchange(false);
                int r = (int)(*va / 262144.0 * 60 * g_rpm_calibration.load()); g_actual_rpm.store(r);
                float c = g_actual_current.load();

                if (g_motor_active.load() && auto_s) {
                    auto_timer++;
                    int d1_counts = (int)(g_measure_delay_time.load() * 50.0f);
                    int d2_counts = (int)(g_measure_time.load() * 50.0f);
                    int d3_counts = (int)(g_stop_delay_time.load() * 50.0f);

                    if (auto_timer > d1_counts && auto_timer <= (d1_counts + d2_counts)) {
                        if (r > peak_rpm) peak_rpm = r;
                        if (c > peak_current) peak_current = c;
                    }

                    if (!measurement_done && (auto_timer >= (d1_counts + d2_counts) || stop_req)) {
                        g_final_rpm.store(peak_rpm); g_final_current.store(peak_current); 
                        bool r_ok = (peak_rpm >= g_rpm_lower_limit.load() && peak_rpm <= g_rpm_upper_limit.load());
                        bool c_ok = (peak_current >= g_curr_lower_limit.load() && peak_current <= g_curr_upper_limit.load());
                        g_judgment_result.store((r_ok && c_ok) ? 1 : 2); measurement_done = true; 
                        AddLog("Captured Peak: RPM=%d, CUR=%.3f", peak_rpm, peak_current);
                    }
                    if (measurement_done) {
                        if (auto_timer >= (d1_counts + d2_counts + d3_counts) || stop_req) {
                            g_motor_active.store(false); auto_s = false; measurement_done = false;
                            AddLog("Test Finished.");
                            time_t now = time(NULL); struct tm* t_i = localtime(&now); char t_b[32], d_b[32]; 
                            strftime(t_b, sizeof(t_b), "%H:%M:%S", t_i); sprintf(d_b, "%02d-%02d-%02d", t_i->tm_year % 100, t_i->tm_mon + 1, t_i->tm_mday);
                            int j = g_judgment_result.load(); 
                            StopEventData newData = {(int)(g_stop_history.size() + 1), (float)g_final_rpm.load(), g_final_current.load(), !g_ser_error.load(), t_b, (j==1?"OK":"NG"), d_b};
                            { std::lock_guard<std::mutex> lock(g_history_mutex); g_stop_history.push_back(newData); }
                            AppendToCSV(newData);
                        }
                    }
                }
                // [v1.2.0] DO1(bit16) = 정격검사 OK, DO2(bit17) = QR검사 OK (이전 DO2 = 검사장비 레디)
                uint32_t t_do = 0; if (g_judgment_result.load() == 1) t_do |= (1 << 16); if (QrIsOk()) t_do |= (1 << 17);
                *do_ptr = t_do; g_do_status.store(t_do); *cw = CW_ENABLE_OPERATION; 
                *tt = g_motor_active.load() ? (int16)g_shared_target_torque_x10.load() : 0;
             }
            osal_usleep(20000); 
        }
        ctx->slavelist[0].state = EC_STATE_INIT; ecx_writestate(ctx, 0); ecx_close(ctx);
        if (!g_ethercat_running) break;
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }
}

void setup_imgui_style(ImGuiIO& io) {
    ImGui::StyleColorsLight(); io.FontGlobalScale = 2.0f; const char* font_path = "C:\\Windows\\Fonts\\malgun.ttf";
    if (GetFileAttributesA(font_path) != INVALID_FILE_ATTRIBUTES) {
        io.Fonts->AddFontFromFileTTF(font_path, 18.0f, NULL, io.Fonts->GetGlyphRangesKorean());
        io.Fonts->AddFontFromFileTTF(font_path, 36.0f, NULL, io.Fonts->GetGlyphRangesKorean());
    }
}
void DrawLamp(const char* label, bool active, ImU32 color_on = IM_COL32(0, 255, 0, 255)) {
    ImGui::BeginGroup(); ImGui::TextUnformatted(label); ImGui::SameLine(); ImVec2 pos = ImGui::GetCursorScreenPos(); float size = 20.0f;
    ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(pos.x + size/2, pos.y + size/2), size/2, active ? color_on : IM_COL32(200, 200, 200, 255)); ImGui::Dummy(ImVec2(size + 10, size)); ImGui::EndGroup();
}

// --- Global UI State ---
GLFWwindow *w_m;
ImGuiContext *ctx_m;
bool app_c = false, show_s = false, show_io = false;
int sel_idx = 0;
double t_val = -10.0; int r_lo = 1350, r_up = 2960; float c_lo = 0.1f, c_up = 5.0f;
float ui_d1 = 0.4f, ui_d2 = 1.2f, ui_d3 = 0.1f, ui_rc = 1.0f, ui_cc = 1.0f;
bool sim = false; int baud = 9600;
int odi = 14, odo = 8, ova = 2;
std::thread ec_t, ser_t;

static bool focus_io = false, focus_s = false, focus_log = false;   // [v1.3.1] 버튼 클릭 시 해당 창을 맨 앞으로

void RenderMainWindow() {
    glfwMakeContextCurrent(w_m); ImGui::SetCurrentContext(ctx_m);
    ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame(); ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0)); ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
    // [v1.3.1] 배경 창이 클릭돼도 앞으로 오지 않게 함 (입출력/설정/로그 창이 배경 뒤로 숨던 문제)
    ImGui::Begin("MainBG", NULL, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBringToFrontOnFocus);
    // [inspector] 화면 분할: 왼쪽 = 기존 rated, 오른쪽 = QR 판정
    float split_w = ImGui::GetContentRegionAvail().x * 0.55f;
    ImGui::BeginChild("RatedPane", ImVec2(split_w, 0), ImGuiChildFlags_Borders);
    if (!app_c) {
        const char* preview = (sel_idx < (int)g_adapters.size()) ? g_adapters[sel_idx].desc.c_str() : "Select Adapter";
        if (ImGui::BeginCombo(u8"인터페이스", preview)) { for (int n = 0; n < (int)g_adapters.size(); n++) if (ImGui::Selectable(g_adapters[n].desc.c_str(), sel_idx == n)) sel_idx = n; ImGui::EndCombo(); }
        if (ImGui::Button(u8"연결", ImVec2(120, 40))) { if (sel_idx < (int)g_adapters.size()) { _mkdir("data"); std::ofstream ofs("data/last_if.txt"); if (ofs.is_open()) ofs << g_adapters[sel_idx].name; strncpy(g_ifname, g_adapters[sel_idx].name.c_str(), 255); g_ifname[255] = '\0'; g_ethercat_running = true; if (ec_t.joinable()) ec_t.join(); ec_t = std::thread(ethercat_thread_func); app_c = true; } }
    } else {
        if (ImGui::Button(u8"입출력 상태 보기", ImVec2(240, 40))) { show_io = true; focus_io = true; }
        ImGui::SameLine(); if (ImGui::Button(u8"설정", ImVec2(100, 40))) { 
            show_s = true; focus_s = true; t_val = (double)g_shared_target_torque_x10.load() / 10.0; 
            r_lo = g_rpm_lower_limit.load(); r_up = g_rpm_upper_limit.load(); 
            c_lo = g_curr_lower_limit.load(); c_up = g_curr_upper_limit.load(); 
            ui_d1 = g_measure_delay_time.load(); ui_d2 = g_measure_time.load(); ui_d3 = g_stop_delay_time.load();
            ui_rc = g_rpm_calibration.load(); ui_cc = g_curr_calibration.load();
            sim = g_curr_sim_mode.load(); baud = g_ser_baud.load(); odi = g_di_offset.load(); odo = g_do_offset.load(); ova = g_va_offset.load(); 
        }
        ImGui::SameLine(); if (ImGui::Button(u8"로그 창", ImVec2(120, 40))) { g_show_log_window = !g_show_log_window; focus_log = g_show_log_window; }
        ImGui::Text(u8"상태: %s %s", g_ethercat_connected ? "Connected" : (g_ethercat_reconnecting ? "Reconnecting..." : "Disconnected"), g_ethercat_connected ? "" : "(Check Connection)");
        ImGui::Separator(); if (ImGui::Button(u8"시작", ImVec2(120, 60))) g_manual_start_trigger.store(true); 
        ImGui::SameLine(); if (ImGui::Button(u8"정지", ImVec2(120, 60))) g_manual_stop_trigger.store(true);
        ImGui::Separator(); ImGui::Columns(2, "DataCols", false);
        ImGui::Text(u8"--- 실시간 데이터 ---"); ImGui::PushFont(ImGui::GetIO().Fonts->Fonts[1]); ImGui::Text(u8"RPM: %d", g_actual_rpm.load()); float ac = g_actual_current.load(); ImGui::Text(u8"전류: %.3f A", (ac < 0.0f ? 0.0f : ac)); ImGui::PopFont();
        ImGui::NextColumn(); ImGui::Text(u8"--- 최종 피크 측정 데이터 ---"); ImGui::PushFont(ImGui::GetIO().Fonts->Fonts[1]); ImGui::Text(u8"최종 RPM: %d", g_final_rpm.load()); float fc = g_final_current.load(); ImGui::Text(u8"최종 전류: %.3f A", (fc < 0.0f ? 0.0f : fc)); int j = g_judgment_result.load(); ImGui::Text(u8"판정 결과: %s", j==1 ? "OK" : (j==2 ? "NG" : "--")); ImGui::PopFont();
        ImGui::Columns(1); ImGui::Separator();
        {
            std::lock_guard<std::mutex> lock(g_history_mutex);
            if (!g_stop_history.empty()) {
                int count = (int)g_stop_history.size(); int start = (std::max)(0, count - 50); int d_count = count - start;
                std::vector<float> vx(d_count), vr(d_count);
                for (int i = 0; i < d_count; ++i) { vx[i] = (float)(start + i); vr[i] = g_stop_history[start+i].rpm; }
                if (ImPlot::BeginPlot(u8"정격검사 RPM", ImVec2(-1, 350))) { 
                    ImPlot::SetupAxis(ImAxis_X1, NULL, ImPlotAxisFlags_NoTickLabels); ImPlot::SetupAxisLimits(ImAxis_X1, (double)start, (double)start + 50, ImGuiCond_Always); 
                    ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 5000, ImGuiCond_Always); ImPlot::SetNextLineStyle(ImVec4(0.0f, 0.44f, 0.74f, 1.0f), 3.0f); ImPlot::PlotLine(u8"RPM", vx.data(), vr.data(), d_count); 
                    double lo = (double)g_rpm_lower_limit.load(), up = (double)g_rpm_upper_limit.load(); ImPlot::SetNextLineStyle(ImVec4(0.85f, 0.33f, 0.1f, 1.0f)); float dx=0, dy=-1000; ImPlot::PlotLine(u8"상하한선", &dx, &dy, 1); 
                    ImPlot::DragLineY(0, &lo, ImVec4(0.85f, 0.33f, 0.1f, 1.0f), 1, ImPlotDragToolFlags_NoInputs); ImPlot::DragLineY(1, &up, ImVec4(0.85f, 0.33f, 0.1f, 1.0f), 1, ImPlotDragToolFlags_NoInputs); ImPlot::EndPlot(); 
                }
            }
        }
    }
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("QrPane", ImVec2(0, 0), ImGuiChildFlags_Borders);
    QrRenderPanel();
    ImGui::EndChild();
    ImGui::End();

    if (show_io) {
        ImGui::SetNextWindowSize(ImVec2(400, 300), ImGuiCond_FirstUseEver);
        if (focus_io) { ImGui::SetNextWindowFocus(); focus_io = false; }
        if (ImGui::Begin(u8"입출력 상태", &show_io)) {
            ImGui::Text(u8"입력 상태 (DI) [Offset: %d]", g_di_offset.load()); uint32_t di = g_di_status.load(); 
            DrawLamp(u8"DI1 정격검사 기동", (di & (1 << 16)), IM_COL32(0, 120, 215, 255)); ImGui::SameLine(); DrawLamp(u8"DI2 QR검사 기동", (di & (1 << 17)), IM_COL32(0, 120, 215, 255)); ImGui::NewLine();
            ImGui::Text(u8"출력 상태 (DO) [Offset: %d]", g_do_offset.load()); uint32_t do_v = g_do_status.load();
            DrawLamp(u8"DO1 정격검사 OK", (do_v & (1 << 16)), IM_COL32(0, 180, 0, 255)); ImGui::SameLine(); DrawLamp(u8"DO2 QR검사 OK", (do_v & (1 << 17)), IM_COL32(0, 180, 0, 255));
            ImGui::Separator(); if (ImGui::Button(u8"창 닫기", ImVec2(120, 40))) show_io = false;
        } ImGui::End();
    }
    if (g_show_reconnect_alarm.load()) {
        ImGui::OpenPopup(u8"통신 알람");
        if (ImGui::BeginPopupModal(u8"통신 알람", NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::Text(u8"이더넷 통신이 끊어졌습니다!\n다시 접속을 시도하고 있습니다...");
            if (ImGui::Button(u8"확인", ImVec2(120, 40))) g_show_reconnect_alarm = false;
            ImGui::EndPopup();
        }
    }
    if (show_s) { 
        ImGui::SetNextWindowSize(ImVec2(650, 800), ImGuiCond_FirstUseEver);
        if (focus_s) { ImGui::SetNextWindowFocus(); focus_s = false; }
        if (ImGui::Begin(u8"설정", &show_s)) { 
            if (ImGui::Button(u8"CSV 데이터를 엑셀로 변환", ImVec2(-1, 60))) ExportAllToExcelAsync();
            if (g_excel_exporting.load()) ImGui::TextColored(ImVec4(0.8f, 0.4f, 0.0f, 1.0f), u8"엑셀 변환 중...");
            ImGui::Separator();
            ImGui::Text(u8"토크 설정 (-100%% ~ 100%%)"); if (ImGui::InputDouble(u8"토크 (%)", &t_val, 1.0, 10.0, "%.1f%%")) { if (t_val < -100.0) t_val = -100.0; if (t_val > 100.0) t_val = 100.0; } 
            ImGui::InputInt(u8"최저 RPM", &r_lo); ImGui::InputInt(u8"최고 RPM", &r_up); ImGui::InputFloat(u8"최저 전류(A)", &c_lo); ImGui::InputFloat(u8"최고 전류(A)", &c_up); 
            ImGui::Separator(); ImGui::InputFloat(u8"측정지연시간(s)", &ui_d1); ImGui::InputFloat(u8"측정시간(s)", &ui_d2); ImGui::InputFloat(u8"정지지연시간(s)", &ui_d3);
            ImGui::Separator(); ImGui::InputFloat(u8"RPM 보정 계수", &ui_rc); ImGui::InputFloat(u8"전류 보정 계수", &ui_cc);
            ImGui::Separator(); ImGui::Text(u8"EtherCAT 오프셋 수동 설정"); ImGui::InputInt(u8"DI 오프셋", &odi); ImGui::InputInt(u8"DO 오프셋", &odo); ImGui::InputInt(u8"VA 오프셋", &ova);
            ImGui::Separator(); ImGui::Checkbox(u8"전류 시뮬레이션", &sim); ImGui::InputText(u8"시리얼 포트", g_ser_port, 32); ImGui::InputInt(u8"보드레이트", &baud); 
            ImGui::Separator(); QrRenderSettings();   // [inspector] QR 설정 (data/qr_settings.txt 에 별도 저장)
            // [inspector v1.1.1] 저장 버튼 하나로 통합 (rated + QR 설정 모두 저장/적용)
            ImGui::Separator();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.45f, 0.80f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 1, 1, 1));
            bool do_save = ImGui::Button(u8"설정 저장 및 적용", ImVec2(-1, 50));
            ImGui::PopStyleColor(2);
            if (do_save) {
                bool saved = SaveSettings(t_val, r_lo, r_up, c_lo, c_up, ui_d1, ui_d2, ui_d3, ui_rc, ui_cc, sim, g_ser_port, baud, odi, odo, ova);
                AddLog(saved ? "Settings saved: torque=%.1f rpm=%d~%d curr=%.2f~%.2f delay=%.2f/%.2f/%.2f cal=%.3f/%.3f sim=%d port=%s baud=%d ofs=%d/%d/%d"
                             : "Settings SAVE FAILED (data/settings.txt): torque=%.1f rpm=%d~%d curr=%.2f~%.2f delay=%.2f/%.2f/%.2f cal=%.3f/%.3f sim=%d port=%s baud=%d ofs=%d/%d/%d",
                       t_val, r_lo, r_up, c_lo, c_up, ui_d1, ui_d2, ui_d3, ui_rc, ui_cc, sim ? 1 : 0, g_ser_port, baud, odi, odo, ova);
                QrSaveEditedSettings();
                g_shared_target_torque_x10.store((int)(t_val * 10.0)); g_rpm_upper_limit.store(r_up); g_rpm_lower_limit.store(r_lo); 
                g_curr_upper_limit.store(c_up); g_curr_lower_limit.store(c_lo); g_measure_delay_time.store(ui_d1); g_measure_time.store(ui_d2); g_stop_delay_time.store(ui_d3);
                g_rpm_calibration.store(ui_rc); g_curr_calibration.store(ui_cc); g_curr_sim_mode.store(sim); g_ser_baud.store(baud); 
                g_di_offset.store(odi); g_do_offset.store(odo); g_va_offset.store(ova); OpenSerial(); show_s = false;
            }
        } ImGui::End();
    }
    if (g_show_log_window) { 
        ImGui::SetNextWindowSize(ImVec2(800, 400), ImGuiCond_FirstUseEver);
        if (focus_log) { ImGui::SetNextWindowFocus(); focus_log = false; }
        if (ImGui::Begin(u8"Log Terminal", &g_show_log_window)) { 
            ImGui::BeginChild("LogRegion", ImVec2(0, 0), true); { std::lock_guard<std::mutex> lock(g_log_mutex); for (const auto& log : g_log_buffer) ImGui::TextUnformatted(log.c_str()); }
            if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1.0f); ImGui::EndChild(); 
        } ImGui::End(); 
    }
    ImGui::Render(); int dw, dh; glfwGetFramebufferSize(w_m, &dw, &dh); glViewport(0, 0, dw, dh);
    glClearColor(1.0f, 1.0f, 1.0f, 1.0f); glClear(GL_COLOR_BUFFER_BIT); ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData()); glfwSwapBuffers(w_m);
}

void main_refresh_callback(GLFWwindow* window) { RenderMainWindow(); }

int main(int argc, char** argv) {
    // --- Performance Optimization ---
    SetPriorityClass(GetCurrentProcess(), REALTIME_PRIORITY_CLASS);
    timeBeginPeriod(1);

    _mkdir("logs"); { std::ofstream f("logs/app_log.txt"); f << "--- Session Start ---" << std::endl; }
    AddLog("Starting Inspector v" INSPECTOR_VERSION " (Rated Ver 65 + QR)...");
    QrLoadSettings();
    srand((unsigned int)time(NULL)); 
    double ui_t_pct = -10.0; int ui_r_up = 2960, ui_r_lo = 1350; float ui_c_up = 5.0f, ui_c_lo = 0.1f;
    float ui_d1 = 0.4f, ui_d2 = 1.2f, ui_d3 = 0.1f, ui_rc = 1.0f, ui_cc = 1.0f;
    bool ui_sim = false; int ui_baud = 9600; int ui_odi = 14, ui_odo = 8, ui_ova = 2;
    if (LoadSettings(ui_t_pct, ui_r_lo, ui_r_up, ui_c_lo, ui_c_up, ui_d1, ui_d2, ui_d3, ui_rc, ui_cc, ui_sim, g_ser_port, ui_baud, ui_odi, ui_odo, ui_ova)) {
        g_shared_target_torque_x10.store((int)(ui_t_pct * 10.0)); g_rpm_upper_limit.store(ui_r_up); g_rpm_lower_limit.store(ui_r_lo);
        g_curr_upper_limit.store(ui_c_up); g_curr_lower_limit.store(ui_c_lo); g_measure_delay_time.store(ui_d1); g_measure_time.store(ui_d2); g_stop_delay_time.store(ui_d3);
        g_rpm_calibration.store(ui_rc); g_curr_calibration.store(ui_cc); g_curr_sim_mode.store(ui_sim); g_ser_baud.store(ui_baud);
        g_di_offset.store(ui_odi); g_do_offset.store(ui_odo); g_va_offset.store(ui_ova);
        t_val = ui_t_pct; r_lo = ui_r_lo; r_up = ui_r_up; c_lo = ui_c_lo; c_up = ui_c_up;
    }
    LoadHistoryFromCSV(); OpenSerial();
    ser_t = std::thread(serial_thread_func);
    ec_adaptert *ad = ec_find_adapters(), *h = ad; while (ad) { g_adapters.push_back({ad->name ? ad->name : "", ad->desc ? ad->desc : ""}); ad = ad->next; } ec_free_adapters(h);
    std::string l_if = "---"; std::ifstream ifs("data/last_if.txt"); if (ifs.is_open()) ifs >> l_if;
    for (size_t i = 0; i < g_adapters.size(); ++i) if (g_adapters[i].name == l_if) { sel_idx = (int)i; break; }
    if (!glfwInit()) { timeEndPeriod(1); return 1; }
    w_m = glfwCreateWindow(1280, 800, "Inspector v" INSPECTOR_VERSION " (Rated 65 + QR)", NULL, NULL);
    if (!w_m) { glfwTerminate(); timeEndPeriod(1); return 1; }
    glfwMaximizeWindow(w_m); glfwFocusWindow(w_m); glfwMakeContextCurrent(w_m); glfwSwapInterval(1);
    IMGUI_CHECKVERSION(); ctx_m = ImGui::CreateContext(); ImGui::SetCurrentContext(ctx_m); ImPlot::CreateContext();
    setup_imgui_style(ImGui::GetIO()); ImGui_ImplGlfw_InitForOpenGL(w_m, true); ImGui_ImplOpenGL3_Init("#version 130");
    glfwSetWindowRefreshCallback(w_m, main_refresh_callback);
    AddLog("UI Ready.");
    QrStart();   // [inspector] 카메라 + QR RS232 스레드
    if (l_if != "---") { strncpy(g_ifname, l_if.c_str(), 255); g_ethercat_running = true; ec_t = std::thread(ethercat_thread_func); app_c = true; }
    while (!glfwWindowShouldClose(w_m)) { glfwPollEvents(); RenderMainWindow(); }
    g_ethercat_running = false; g_serial_running = false;
    if (ec_t.joinable()) ec_t.join(); if (ser_t.joinable()) ser_t.join();
    QrStop();
    ImPlot::DestroyContext(); ImGui::DestroyContext(); glfwTerminate(); 
    timeEndPeriod(1);
    return 0;
}
