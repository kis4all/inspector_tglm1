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

[자가진단]  bin\qr_selftest.exe <이미지> models   -> 인식된 QR 문자열 출력
  QR 결과는 rated 판정/EtherCAT DO 와 독립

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
