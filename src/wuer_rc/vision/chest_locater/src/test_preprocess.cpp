#include <opencv2/opencv.hpp>
#include <thread>
#include <mutex>
#include <atomic>

struct Config
{
    int hue_low = 30, sat_low = 80, val_low = 70;
    int hue_sv_wrong = 70, hue_hue_wrong = 70;
    int red_low = 170, red_high = 185;
    int kernel = 3, blur = 3;
} cfg;

const char *WIN_NAMES[] = {
    "1.Original", "2.GaussianBlur", "3.HSV",
    "4.H channel", "5.S channel", "6.V channel",
    "7.inRange(H)", "8.MorphClose", "9.Filled H",
    "10.SV Filtered", "11.HueConnected", "12.Final Output", "13.Outer Layer"};
const int N_WIN = 13;

std::mutex g_mutex;
cv::Mat g_frames[N_WIN];
std::atomic<bool> g_updated{false};
std::atomic<bool> g_running{true};

void on_trackbar(int, void *) {}

cv::Mat g_frames_raw[N_WIN];

void on_mouse(int event, int x, int y, int, void *userdata)
{
    if (event != cv::EVENT_LBUTTONDOWN)
        return;
    int idx = *(int *)userdata;
    if (idx < 0 || idx >= N_WIN)
        return;
    cv::Mat &m = g_frames_raw[idx];
    if (m.empty() || x < 0 || x >= m.cols || y < 0 || y >= m.rows)
        return;
    if (m.channels() == 1)
    {
        uchar v = m.at<uchar>(y, x);
        std::cout << "[" << WIN_NAMES[idx] << "] (" << x << "," << y << ") = " << (int)v << std::endl;
    }
    else
    {
        cv::Vec3b v = m.at<cv::Vec3b>(y, x);
        std::cout << "[" << WIN_NAMES[idx] << "] (" << x << "," << y << ") = B:" << (int)v[0]
                  << " G:" << (int)v[1] << " R:" << (int)v[2] << std::endl;
    }
}

void setup_windows()
{
    static int ids[N_WIN];
    for (int i = 0; i < N_WIN; i++)
    {
        cv::namedWindow(WIN_NAMES[i]);
        ids[i] = i;
        cv::setMouseCallback(WIN_NAMES[i], on_mouse, &ids[i]);
    }
    cv::createTrackbar("red_low", WIN_NAMES[6], &cfg.red_low, 255, on_trackbar);
    cv::createTrackbar("red_high", WIN_NAMES[6], &cfg.red_high, 255, on_trackbar);
    cv::createTrackbar("sat_low", WIN_NAMES[9], &cfg.sat_low, 255, on_trackbar);
    cv::createTrackbar("val_low", WIN_NAMES[9], &cfg.val_low, 255, on_trackbar);
    cv::createTrackbar("hue_low", WIN_NAMES[10], &cfg.hue_low, 255, on_trackbar);
    cv::createTrackbar("kernel", WIN_NAMES[7], &cfg.kernel, 15, on_trackbar);
    cv::createTrackbar("blur", WIN_NAMES[1], &cfg.blur, 15, on_trackbar);
}

cv::Mat to_show(const cv::Mat &m)
{
    if (m.channels() == 1)
    {
        double ma;
        cv::minMaxLoc(m, nullptr, &ma);
        cv::Mat d;
        m.convertTo(d, CV_8U, ma > 0 ? 255.0 / ma : 1.0);
        return d;
    }
    return m.clone();
}

void display_loop()
{
    while (g_running)
    {
        if (g_updated.exchange(false))
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            for (int i = 0; i < N_WIN; i++)
                if (!g_frames[i].empty())
                    cv::imshow(WIN_NAMES[i], g_frames[i]);
        }
        if (cv::waitKey(10) == 27)
            g_running = false;
    }
}

void process(const cv::Mat &frame)
{
    std::lock_guard<std::mutex> lock(g_mutex);

    int bs = std::max(1, cfg.blur * 2 + 1);
    cv::Mat blurred, hsv;
    cv::GaussianBlur(frame, blurred, cv::Size(bs, bs), 0);

    cv::cvtColor(blurred, hsv, cv::COLOR_BGR2HSV);
    std::vector<cv::Mat> ch;
    cv::split(hsv, ch);
    cv::Mat &H = ch[0], &S = ch[1], &V = ch[2];

    cv::Mat inrange_mask;
    cv::inRange(H, cfg.red_low, cfg.red_high, inrange_mask);

    int ks = std::max(1, cfg.kernel * 2 + 1);
    cv::Mat kernel_mat = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(ks, ks));
    cv::Mat closed;
    cv::morphologyEx(inrange_mask, closed, cv::MORPH_CLOSE, kernel_mat);

    cv::Mat filled_H = cv::Mat::ones(H.size(), H.type()) * cfg.hue_hue_wrong;
    filled_H.setTo((cfg.red_low + cfg.red_high) / 2, closed);

    // hue_channel_connector: move low-H +180 FIRST, BEFORE SV filter
    cv::Mat hue_mask;
    cv::compare(H, cfg.hue_low, hue_mask, cv::CMP_LT);
    cv::Mat hue_connected = filled_H.clone();
    cv::add(H, 180, hue_connected, hue_mask);

    // SV filter: applied AFTER hue connect — white pixels (S=0) now get 70
    cv::Mat sv_mask;
    cv::compare(S, cfg.sat_low, sv_mask, cv::CMP_LT);
    cv::Mat v_mask;
    cv::compare(V, cfg.val_low, v_mask, cv::CMP_LT);
    cv::bitwise_or(sv_mask, v_mask, sv_mask);
    cv::Mat connected = hue_connected.clone();
    connected.setTo(cfg.hue_sv_wrong, sv_mask);

    // extract outermost contour, fill inner patterns
    cv::Mat target_mask;
    cv::compare(connected, cfg.hue_hue_wrong, target_mask, cv::CMP_NE);
    cv::Mat not_sv;
    cv::compare(connected, cfg.hue_sv_wrong, not_sv, cv::CMP_NE);
    cv::bitwise_and(target_mask, not_sv, target_mask);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(target_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    cv::Mat outer = cv::Mat::zeros(connected.size(), CV_8UC1);
    for (const auto &c : contours)
        if (cv::contourArea(c) >= 300)
            cv::drawContours(outer, std::vector<std::vector<cv::Point>>{c}, 0, 255, cv::FILLED);

    // Fill g_frames for display, and g_frames_raw for pixel inspection
    static auto setf = [](int i, const cv::Mat &m)
    { g_frames[i] = to_show(m); g_frames_raw[i] = m.clone(); };
    setf(0, frame);
    setf(1, blurred);
    setf(2, hsv);
    setf(3, H);
    setf(4, S);
    setf(5, V);
    setf(6, inrange_mask);
    setf(7, closed);
    setf(8, filled_H);
    setf(9, hue_connected);
    setf(10, connected);
    setf(11, connected);
    setf(12, outer);

    g_updated = true;
}

int main()
{
    cv::VideoCapture cap(3, cv::CAP_V4L2);
    if (!cap.isOpened())
    {
        std::cerr << "Cannot open camera 3" << std::endl;
        return 1;
    }
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
    cap.set(cv::CAP_PROP_FPS, 100);

    setup_windows();

    std::thread display_thread(display_loop);

    cv::Mat frame;
    while (g_running)
    {
        cap >> frame;
        if (frame.empty())
        {
            std::cerr << "Empty frame" << std::endl;
            break;
        }
        process(frame);
    }

    g_running = false;
    display_thread.join();
    return 0;
}
