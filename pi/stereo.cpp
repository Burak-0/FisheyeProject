// Persistent worker for rig.py. Camera input is packed BGR. Pi A returns
// rectified gray. Pi B returns a JSON line, RGB bytes and float depth in metres.
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

using namespace cv;
using namespace std;

struct Object {
    Rect box;
    float depth;
};

static vector<Object> detect(const Mat &z, double maxDepth, int minArea) {
    // Same 3x3 depth discontinuity test as experiments/detect.py.
    Mat valid = (z > 0) & (z <= maxDepth);
    Mat d = Mat::zeros(z.size(), CV_32F);
    z.copyTo(d, valid);
    Mat nearZ, farZ;
    erode(d, nearZ, Mat());
    dilate(d, farZ, Mat());
    Mat mask = (farZ - nearZ) < 0.05 * d;
    morphologyEx(mask, mask, MORPH_OPEN, getStructuringElement(MORPH_RECT, Size(5, 5)));

    Mat labels, stats, centres;
    int n = connectedComponentsWithStats(mask, labels, stats, centres);
    vector<Object> objects;
    vector<float> values;
    for (int i = 1; i < n; ++i) {
        const int *s = stats.ptr<int>(i);
        if (s[CC_STAT_AREA] < minArea) continue;
        Rect box(s[0], s[1], s[2], s[3]);
        values.clear();
        for (int y = box.y; y < box.br().y; ++y) {
            const int *row = labels.ptr<int>(y);
            for (int x = box.x; x < box.br().x; ++x)
                if (row[x] == i) values.push_back(z.at<float>(y, x));
        }
        auto mid = values.begin() + values.size() / 2;
        nth_element(values.begin(), mid, values.end());
        float median = *mid;
        if (values.size() % 2 == 0) median = (median + *max_element(values.begin(), mid)) / 2;
        objects.push_back({box, median});
    }
    sort(objects.begin(), objects.end(),
         [](const Object &a, const Object &b) { return a.box.x < b.box.x; });
    return objects;
}

// StereoBM searches left to right in the rotated images. The bottom camera
// is first. P2 tells us which axis carries disparity and which way to search.
static void orient(const Mat &src, Mat &dst, bool vertical, double shift, bool undo = false) {
    if (vertical)
        rotate(src, dst, ((shift < 0) != undo) ? ROTATE_90_CLOCKWISE : ROTATE_90_COUNTERCLOCKWISE);
    else if (shift < 0)
        flip(src, dst, 1);
    else
        dst = src;
}

static void writeMat(const Mat &m) {
    CV_Assert(m.isContinuous());
    cout.write(reinterpret_cast<const char *>(m.data), m.total() * m.elemSize());
}

int main(int argc, char **argv) try {
    if (argc != 9)
        throw runtime_error(
            "Run via rig.py: role calibration width disparities block minArea maxDepth threads");
    ios::sync_with_stdio(false);
    setNumThreads(stoi(argv[8]));
    const bool top = string(argv[1]) == "top";
    FileStorage fs(argv[2], FileStorage::READ);
    if (!fs.isOpened()) throw runtime_error("Cannot open calibration");
    const Size input((int)fs["image_width"], (int)fs["image_height"]);
    const int width = stoi(argv[3]), nd = stoi(argv[4]), block = stoi(argv[5]), minArea = stoi(argv[6]);
    const double maxDepth = stod(argv[7]);
    if (width < 64 || width > input.width || input.width > 4096 || input.height < 1 ||
        input.height > 3072)
        throw runtime_error("Check calibration and output width");
    const double scale = double(width) / input.width;
    const Size size(width, cvRound(input.height * scale));
    if (abs(size.height - input.height * scale) > 1e-6)
        throw runtime_error("Choose a width that preserves the aspect ratio");

    Mat K, D, R, P, other;
    fs[top ? "K1" : "K2"] >> K;
    fs[top ? "D1" : "D2"] >> D;
    fs[top ? "R1" : "R2"] >> R;
    fs["P2"] >> P;
    fs["P1"] >> other;
    if (P.size() != Size(4, 3) || other.size() != P.size() ||
        norm(P.colRange(0, 3), other.colRange(0, 3), NORM_INF) > 1e-4)
        throw runtime_error("Need zero-disparity stereo calibration with matching intrinsics");
    P.rowRange(0, 2) *= scale;
    for (int i = 0; i < 2; ++i)
        P.at<double>(i, 2) += (scale - 1) * 0.5;
    const bool vertical = abs(P.at<double>(1, 3)) > abs(P.at<double>(0, 3));
    const double shift = P.at<double>(vertical ? 1 : 0, 3);
    if (!isfinite(shift) || shift == 0 || nd < 16 || nd % 16 ||
        nd + block >= (vertical ? size.height : size.width) || block < 5 || block % 2 == 0 ||
        block > 51 || block >= min(size.width, size.height))
        throw runtime_error("Invalid projection or matcher settings for output size");

    // Build fixed-point maps once. Remap straight to processing resolution.
    Mat m1, m2;
    string model = (string)fs["model"];
    if (model == "fisheye")
        fisheye::initUndistortRectifyMap(K, D, R, P.colRange(0, 3), size, CV_16SC2, m1, m2);
    else if (model == "pinhole")
        initUndistortRectifyMap(K, D, R, P.colRange(0, 3), size, CV_16SC2, m1, m2);
    else
        throw runtime_error("Unknown lens model");
    // The rectified optical frame relative to the physical bottom optical frame.
    Mat rv;
    Rodrigues(R.t(), rv);
    double angle = norm(rv);
    rv *= angle > 0 ? sin(angle / 2) / angle : 0;
    cout << setprecision(12) << "{\"input\":[" << input.width << "," << input.height
         << "],\"width\":" << width << ",\"height\":" << size.height << ",\"intrinsics\":["
         << P.at<double>(0, 0) << "," << P.at<double>(1, 1) << "," << P.at<double>(0, 2) << ","
         << P.at<double>(1, 2) << "],\"rotation\":[" << rv.at<double>(0) << "," << rv.at<double>(1)
         << "," << rv.at<double>(2) << "," << cos(angle / 2) << "]}" << endl;
    Ptr<StereoBM> bm;
    if (!top) bm = StereoBM::create(nd, block);
    Mat raw(input, CV_8UC3), upper(size, CV_8U), rect, gray, a, b, disp, aligned, rgb, depth;
    while (cin.read((char *)raw.data, raw.total() * 3)) {
        remap(raw, rect, m1, m2, INTER_LINEAR);
        cvtColor(rect, gray, COLOR_BGR2GRAY);
        if (top) {
            writeMat(gray);
        } else {
            if (!cin.read((char *)upper.data, upper.total())) return 1;
            orient(gray, b, vertical, shift);
            orient(upper, a, vertical, shift);
            bm->compute(b, a, disp);
            orient(disp, aligned, vertical, shift, true);
            // OpenCV uses 1/16 pixel units. Keep invalid pixels as NaN for ROS.
            depth.create(size, CV_32F);
            const float factor = float(16 * abs(shift));
            for (int y = 0; y < size.height; ++y) {
                auto src = aligned.ptr<short>(y);
                auto out = depth.ptr<float>(y);
                for (int x = 0; x < size.width; ++x)
                    out[x] = src[x] > 0 ? factor / src[x] : numeric_limits<float>::quiet_NaN();
            }
            auto objects = detect(depth, maxDepth, minArea);
            cout << "[";
            for (size_t i = 0; i < objects.size(); ++i) {
                Rect box = objects[i].box;
                if (i) cout << ",";
                cout << "[" << box.x << "," << box.y << "," << box.width << "," << box.height << ","
                     << objects[i].depth << "]";
            }
            cout << "]\n";
            cvtColor(rect, rgb, COLOR_BGR2RGB);
            writeMat(rgb);
            writeMat(depth);
        }
        cout.flush();
    }
    return 0;
} catch (const exception &e) {
    cerr << "stereo: " << e.what() << endl;
    return 1;
}
