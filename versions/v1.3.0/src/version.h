// Inspector 프로그램 버전
//  - 빌드하면 bin\inspector.exe 와 함께 bin\inspector_v<버전>.exe 가 만들어진다 (버전별 실행 파일 보존)
//  - 이전 버전으로 복원: restore_version.bat <버전>   (예: restore_version.bat 1.0.0)
//  - 프로그램을 고칠 때마다 아래 버전을 올리고, 변경 내용을 README.txt [버전 기록]에 적는다
//
//  1.0.0  최초: rated_65 + QR 판정 (카메라 영상 + 인식 박스)
//  1.1.0  QR 영상 오른쪽에 트리거 시 마지막 인식 QR 확대 이미지 + 인식 문자열 표시
//  1.1.1  설정 창 저장 버튼 통합: 맨 아래 [설정 저장 및 적용] 이 rated + QR 설정 모두 저장
//  1.1.2  카메라 검은 화면 대응: MSMF(HW변환 끔) 우선, 실제 영상 확인 후 연결, 검은 프레임 지속 시 재연결
//  1.2.0  I/O 변경: DI1 정격검사 기동, DI2 QR검사 기동, DO1 정격검사 OK, DO2 QR검사 OK (레디 출력 삭제). 설정 기본값 = 현장 설정값
//  1.3.0  QR 카메라 영상 직사각형 ROI (화면에서 드래그 편집, ROI 밖 검은색, 인식도 ROI 안에서만)
#pragma once
#define INSPECTOR_VERSION "1.3.0"
