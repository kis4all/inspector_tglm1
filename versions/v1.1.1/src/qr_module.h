// QR 판정 모듈 (WeChatQRCode + USB 카메라 + RS232 트리거)
//
//  RS232 수신 "qrtriger"  -> 트리거
//  트리거 후 timeout(기본 3초) 안에 QR 1개 이상 인식 -> "qr1end" 송신 (QR OK)
//  timeout 동안 인식 실패                           -> "qr2end" 송신 (QR NG)
//
// rated(EtherCAT) 기능과는 완전히 독립적으로 동작한다.
#pragma once

struct QrSettings {
    int   cam_index   = 0;       // 카메라 번호 (0,1,2...)
    int   res_idx     = 0;       // kResName[] 인덱스 (640x480 ~ 1920x1080)
    bool  flip_v      = true;    // 카메라 영상 상하 반전
    char  port[32]    = "COM1";  // QR 트리거용 RS232 포트 (전류계 포트와 별도)
    int   baud        = 9600;    // 8N1 고정
    float timeout_s   = 3.0f;    // 트리거 후 인식 대기 시간
    bool  live_detect = true;    // 트리거가 없을 때도 화면에 인식 박스 표시
    bool  manual_send = false;   // 화면 [QR 트리거] 버튼 결과도 RS232로 qr1end/qr2end 송신
};

extern QrSettings g_qr_cfg;

void QrLoadSettings();          // data/qr_settings.txt
void QrSaveSettings();
void QrStart();                 // 모델 로드 + 카메라/시리얼 스레드 시작
void QrStop();
void QrApplySettings();         // 설정 변경 후 카메라/포트 재연결
void QrManualTrigger();         // 화면의 [QR 트리거] 버튼 (통신 없이 스캔 검증)

void QrRenderPanel();           // 오른쪽 QR 화면 (ImGui child 안에서 호출)
void QrRenderSettings();        // 설정 창 안의 QR 설정 항목 (편집만)
void QrSaveEditedSettings();    // 설정 창 [설정 저장 및 적용] 버튼에서 호출: QR 편집값 저장/적용
