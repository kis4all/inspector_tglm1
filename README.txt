Inspector = rated_65 (EtherCAT 정격검사) + QR 판정 (WeChatQRCode)
=================================================================

[화면]
  왼쪽 55% : 기존 rated_65 화면 (기능 변경 없음)
  오른쪽   : QR 판정 화면 (판정 표시, 카메라 영상, 판정 기록)

[QR RS232 동작]  (전류계 포트와 별도 포트, 8N1)
  수신 "qrtriger"            -> 트리거, 인식 대기 시작 (대소문자 무시, 종료문자 무관)
  대기시간(기본 3초) 안에 QR 1개 이상 인식 -> "qr1end\r\n" 송신, 화면 QR OK
  대기시간 동안 인식 실패                 -> "qr2end\r\n" 송신, 화면 QR NG
  대기 중 다시 들어온 트리거는 무시
  화면 [QR 트리거] 버튼: 통신 없이 같은 방식으로 스캔 검증 (기본: RS232 송신 안 함,
                         설정에서 "버튼 결과도 RS232 송신" 체크 시 송신)

[EtherCAT I/O]  (v1.2.0~, L7NH 0x60FD / 0x60FE:01)
  DI1 (I/O 11핀, 0x60FD bit16) : 정격검사 기동 (상승 에지)
  DI2 (I/O 12핀, 0x60FD bit17) : QR검사 기동 (상승 에지) -> RS232 트리거와 같은 방식으로 인식 대기
                                 결과는 DO2 로만 출력, RS232 qr1end/qr2end 는 송신하지 않음
  DO1 (I/O 1,2핀,  bit16)      : 정격검사 OK  (판정 OK 이면 ON, 새 검사 시작/NG 이면 OFF)
  DO2 (I/O 17,18핀, bit17)     : QR검사 OK    (QR 판정 OK 이면 ON, 새 트리거/NG 이면 OFF)
                                 RS232/버튼 트리거로 OK 판정돼도 ON
  (이전 버전의 DO2 = 검사장비 레디 출력은 삭제)
  드라이브 설정: DI2(0x2201)는 "할당하지 않음"이어야 한다. 공장 초기값 0x0002(NOT, 역방향 리미트)이면
    음수 토크 운전 중 DI2 ON 시 모터가 정지하므로, 프로그램이 EtherCAT 연결 때마다 0x2201 을 읽어
    기능이 할당돼 있으면 기능 비트(하위 8비트)만 0 으로 쓴다 (RAM, EEPROM 저장 안 함). 로그에 기록.
    DO1/DO2(0x2210/0x2211)는 기존처럼 "할당하지 않음" + 비트마스크(0x60FE:02.16/17) 설정 상태여야 한다.

[자가진단]  bin\qr_selftest.exe <이미지> models   -> 인식된 QR 문자열 출력

[설정]  설정 창 하단 "QR 리더 설정" -> data\qr_settings.txt
  카메라 번호, 해상도, QR 시리얼 포트(기본 COM1), 보드레이트(기본 9600), 대기시간
  rated 설정은 기존과 동일하게 data\settings.txt

[기록]
  data\qr_YY-MM-DD.csv   (시간, OK/NG, 구분(RS232/수동), 인식 내용)
  logs\app_log.txt       (rated 로그와 함께 기록)

[폴더]
  src\main.cpp              rated_65.cpp 기반 + 화면분할/QR 연결
  src\qr_module.cpp/.h      카메라, WeChatQRCode 인식, RS232 트리거
  src\rated_65_original.cpp 원본 보존
  models\                   WeChatQRCode 모델 4개 (huggingface opencv/qrcode_wechatqrcode)
  third_party\              imgui(+implot,glfw), SOEM, libxlsxwriter, zlib, OpenCV 소스/설치본
  bin\                      실행 폴더 (inspector.exe + OpenCV DLL + models)

[빌드]  필요: Visual Studio Build Tools (C++), CMake, Git
  build_opencv.bat   OpenCV 4.12 + contrib 빌드 (최초 1회, 수십 분)
                     소스(third_party\opencv_src, opencv_contrib_src)가 없으면 git 으로 4.12.0 을 받는다
                     (git 저장소에는 OpenCV 소스/설치본, build, bin 폴더가 들어 있지 않다 -> .gitignore)
  build.bat          bin\inspector.exe 빌드

[배포]
  bin 폴더 전체를 복사. 대상 PC에는 Npcap(WinPcap 호환 모드)과
  Visual C++ 재배포 패키지(x64)가 필요. 경로에 한글이 없는 폴더에 둘 것.

[QR 화면 구성 (v1.1.0~)]
  카메라 실시간 영상(왼쪽) | 마지막 인식 QR 확대 이미지 + 인식 문자열(오른쪽)
  트리거(RS232 / 버튼)로 QR OK 판정될 때의 QR 부분만 잘라 확대 표시. 여러 개 인식 시 마지막 것.
  NG 이거나 새 트리거 대기 중에는 직전 OK 의 이미지/문자열이 그대로 남는다 (상단에 인식 시각 표시).

[버전 관리]
  현재 버전: src\version.h 의 INSPECTOR_VERSION (창 제목, QR 화면, 로그에 표시)
  build.bat 빌드 시 자동 보존:
    bin\inspector_v<버전>.exe       버전별 실행 파일 (bin 안에 있어 DLL/models 그대로 사용, 바로 실행 가능)
    versions\v<버전>\               그 버전의 src, CMakeLists.txt, README.txt
  프로그램 수정 시: version.h 의 버전을 올린 뒤 빌드 (안 올리면 같은 버전 파일을 덮어씀)
  복원:
    restore_version.bat              보존된 버전 목록
    restore_version.bat 1.0.0        bin\inspector.exe 를 v1.0.0 으로 교체 (기존 것은 inspector_before_restore.exe)
    restore_version.bat 1.0.0 src    소스도 v1.0.0 으로 되돌림
    또는 bin\inspector_v1.0.0.exe 를 직접 실행

[버전 기록]
  1.0.0  2026-11-18  rated_65 + QR 판정 (카메라 영상 + 인식 박스, 인식 내용 한 줄 표시)
  1.1.0  2026-11-19  QR 영상 오른쪽에 트리거 시 마지막 인식 QR 확대 이미지 + 그 아래 인식 문자열 표시
                     (영상 위 "인식 내용" 한 줄은 오른쪽 패널로 이동), 버전 표시/보존/복원 추가
  1.1.1  2026-11-19  설정 창 저장 버튼 통합. 맨 아래 [설정 저장 및 적용] 하나로 rated(data\settings.txt)
                     + QR(data\qr_settings.txt) 모두 저장/적용. (이전: 맨 아래 버튼은 QR 설정만 저장해서
                     rated 설정이 저장되지 않는 문제) 저장 결과를 로그에 기록
  1.1.2  2026-11-19  카메라가 연결돼도 화면이 검게 나오는 문제 대응 (DSHOW 로는 빈 프레임만 수신,
                     Windows 카메라 앱은 정상). MSMF(하드웨어 변환 끔)를 먼저 사용하고, 요청 해상도가 안 되면
                     1920x1080 으로 자동 전환, 그래도 안 되면 DSHOW. 실제 영상이 나와야 연결로 판단하고
                     검은 프레임이 계속되면 화면에 표시 후 자동 재연결. 상태 줄에 백엔드/실제 해상도 표시
  1.2.0  2026-11-20  EtherCAT I/O 변경: DI1 정격검사 기동, DI2 QR검사 기동(신규), DO1 정격검사 OK,
                     DO2 QR검사 OK (이전 DO2 = 검사장비 레디 삭제). 정격 기동 조건에서 0x60FD bit0(NOT) 제거.
                     연결 시 드라이브 0x2201(DI2) 기능을 "할당하지 않음"으로 설정. 입출력 상태 창 램프 이름 변경.
                     소스 설정 기본값을 현장 설정값으로 변경 (토크 -10%, RPM 1350~2960, 전류 0.1~5A,
                     지연 0.4/1.2/0.1s, DI 오프셋 14 / QR: 1920x1080, 실시간 인식 표시 끔). RS232 QR 동작은 그대로
  1.3.0  2026-11-20  QR 카메라 영상 직사각형 ROI. QR 화면 상단 [ROI 사용] [ROI 편집] [ROI 초기화].
                     편집 중: 전체 영상 위에 노란 ROI 표시, 모서리/변 드래그=크기, 안쪽 드래그=이동,
                     바깥 드래그=새로 그리기, 마우스를 놓으면 저장(data\qr_settings.txt 뒤에 5줄 추가).
                     ROI 사용 시 ROI 밖은 검은색으로 채워 표시하고 인식/확대 이미지도 그 영상 기준.
                     (확인) QR OK(DO2) 는 다음 트리거(화면 버튼/DI2/RS232) 가 들어오면 바로 OFF 로 리셋됨
  1.3.1  2026-11-23  [입출력 상태 보기] [설정] (및 로그 창) 창이 바깥을 클릭하면 사라지고 버튼을 다시 눌러도
                     안 나타나던 문제 수정. 원인: 전체화면 배경 창이 클릭되면 앞으로 와서 창을 가림.
                     배경 창은 앞으로 오지 않게 하고, 버튼을 누르면 해당 창을 맨 앞으로 가져옴
  1.3.2  2026-12-14  토크를 올려도(서보 단독 포함) 약 1000rpm 에서 멈추는 문제 대응.
                     원인: 드라이브의 토크 제어 시 속도 제한(0x230E) 값이 낮음.
                     EtherCAT 연결 때마다 0x230D/0x230E/0x6080/0x607F/0x6072/0x60E0/0x60E1 을 읽어 로그에 기록하고
                     0x230E 가 4000rpm 미만이면 4000rpm 으로 쓴다 (RAM 에만, EEPROM 저장 안 함 -> 연결 때마다 재확인)
  1.3.3  2026-12-30  EtherCAT 드라이브가 접속되지 않던 문제 수정 ("Failed to reach OPERATIONAL state" 반복).
                     원인: OP 요청 전에 출력(프로세스 데이터)을 보내지 않고, OP 대기 중 최대 200ms 동안 송신이 끊겨
                     드라이브 SM watchdog(100ms)이 만료 -> AL 0x001B 로 OP 거부 (타이밍에 따라 되던 것이 거의 매번 실패).
                     수정: OP 요청 전 출력 0 을 먼저 송신, OP 대기 중 약 5ms 간격으로 계속 송신.
                     PRE_OP 도달 확인 + ecx_readstate 후 SDO 사용 (이전에는 INIT 상태에서 SDO 를 보내 PDO 오프셋 읽기가 항상 실패).
                     드라이브 SDO 설정(운전모드/0x230E/0x2201 등)은 OP 전 PRE_OP 단계에서 수행 (OP 중 송신 공백 방지).
                     실패 시 로그에 슬레이브 상태와 AL 상태 코드 기록
