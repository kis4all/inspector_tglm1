// QR 모델/인식 자가진단:  qr_selftest.exe <image> [models_dir]
#include <opencv2/imgcodecs.hpp>
#include <opencv2/wechat_qrcode.hpp>
#include <cstdio>
#include <string>

int main(int argc, char** argv) {
    if (argc < 2) { printf("usage: qr_selftest <image> [models_dir]\n"); return 2; }
    std::string m = argc > 2 ? argv[2] : "models";
    try {
        cv::wechat_qrcode::WeChatQRCode det(m + "/detect_2021nov.prototxt", m + "/detect_2021nov.caffemodel",
                                            m + "/sr_2021nov.prototxt", m + "/sr_2021nov.caffemodel");
        cv::Mat img = cv::imread(argv[1]);
        if (img.empty()) { printf("cannot read image: %s\n", argv[1]); return 3; }
        std::vector<cv::Mat> pts;
        auto res = det.detectAndDecode(img, pts);
        printf("detected: %zu\n", res.size());
        for (auto& s : res) printf("  [%s]\n", s.c_str());
        return res.empty() ? 1 : 0;
    } catch (const cv::Exception& e) { printf("error: %s\n", e.what()); return 4; }
}
