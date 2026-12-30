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
