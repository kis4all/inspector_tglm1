// QR 판정 모듈 (WeChatQRCode + USB 카메라 + RS232 트리거)
//
//  RS232 수신 "qrtriger"  -> 트리거
//  트리거 후 timeout(기본 3초) 안에 QR 1개 이상 인식 -> "qr1end" 송신 (QR OK)
//  timeout 동안 인식 실패                           -> "qr2end" 송신 (QR NG)
//
// rated(EtherCAT) 기능과는 완전히 독립적으로 동작한다.
#pragma once

// [v1.2.0] EtherCAT 연동
//  DI2 (0x60FD bit17) 상승 -> QrDiTrigger() -> RS232 트리거와 같은 방식으로 인식 대기 시작
//                             (결과는 DO2 로만 출력, RS232 qr1end/qr2end 는 송신하지 않음)
//  DO2 (0x60FE:01 bit17)   = QrIsOk()  (마지막 QR 판정이 OK 이면 ON, 새 트리거/NG 이면 OFF)
//  기존 RS232 트리거/송신 동작은 그대로 유지
//
// 기본값 = 현장 설정값 (bin\data\qr_settings.txt, 2026-11-19 기준)
struct QrSettings {
    int   cam_index   = 0;       // 카메라 번호 (0,1,2...)
    int   res_idx     = 6;       // kResName[] 인덱스 (640x480 ~ 1920x1080), 6 = 1920x1080
    bool  flip_v      = true;    // 카메라 영상 상하 반전
    char  port[32]    = "COM1";  // QR 트리거용 RS232 포트 (전류계 포트와 별도)
    int   baud        = 9600;    // 8N1 고정
    float timeout_s   = 3.0f;    // 트리거 후 인식 대기 시간
    bool  live_detect = false;   // 트리거가 없을 때도 화면에 인식 박스 표시
    bool  manual_send = false;   // 화면 [QR 트리거] 버튼 결과도 RS232로 qr1end/qr2end 송신
    // [v1.3.0] 직사각형 ROI (영상 크기 대비 0~1 비율, 상하 반전 후 화면 기준). ROI 밖은 검은색으로 채우고 인식도 ROI 안에서만
    bool  roi_on      = false;
    float roi_x = 0.0f, roi_y = 0.0f, roi_w = 1.0f, roi_h = 1.0f;
};

extern QrSettings g_qr_cfg;

void QrLoadSettings();          // data/qr_settings.txt
void QrSaveSettings();
void QrStart();                 // 모델 로드 + 카메라/시리얼 스레드 시작
void QrStop();
void QrApplySettings();         // 설정 변경 후 카메라/포트 재연결
void QrManualTrigger();         // 화면의 [QR 트리거] 버튼 (통신 없이 스캔 검증)
void QrDiTrigger();             // [v1.2.0] DI2 기동 신호 (EtherCAT 스레드에서 호출, 잠금 없음)
bool QrIsOk();                  // [v1.2.0] DO2 출력용: 현재 QR 판정이 OK 인지 (잠금 없음)

void QrRenderPanel();           // 오른쪽 QR 화면 (ImGui child 안에서 호출)
void QrRenderSettings();        // 설정 창 안의 QR 설정 항목 (편집만)
void QrSaveEditedSettings();    // 설정 창 [설정 저장 및 적용] 버튼에서 호출: QR 편집값 저장/적용
