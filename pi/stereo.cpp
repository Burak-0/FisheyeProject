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

// The torus maps read K, D and R directly, so a damaged file must stop here.
static void readLens(const FileStorage &fs, const string &number, Mat &K, Mat &D, Mat &R) {
    auto read = [&](const string &name, int count, Mat &m) {
        fs[name + number] >> m;
        if (m.total() != size_t(count) || m.channels() != 1 || !checkRange(m))
            throw runtime_error("Missing or invalid " + name + number + " in calibration");
        m.convertTo(m, CV_64F);
    };
    read("K", 9, K);
    read("D", 4, D);
    read("R", 9, R);
    K = K.reshape(1, 3);
    R = R.reshape(1, 3);
    if (!(K.at<double>(0, 0) > 0 && K.at<double>(1, 1) > 0))
        throw runtime_error("Invalid focal length in K" + number);
    if (norm(R * R.t(), Mat::eye(3, 3, CV_64F), NORM_INF) > 1e-3)
        throw runtime_error("R" + number + " is not a rotation");
}

// Torus mode: one lens looks up, the other down. Both images are unrolled onto a
// cylinder around the baseline. Columns are azimuth (centre column = forward,
// left of it = left) and row = cy - f*tan(elevation), so disparity is f*B/range
// where range is the horizontal distance from the baseline axis.
// R takes camera directions to the rig frame: x forward, y left, z up.
static void torusMaps(const Mat &K, const Mat &D, const Mat &R, Size input, Size size, double f,
                      double thetaMax, Mat &m1, Mat &m2, Mat &valid) {
    Mat mx(size, CV_32F), my(size, CV_32F);
    valid.create(size, CV_8U);
    const Matx33d r = R;
    const double fx = K.at<double>(0, 0), fy = K.at<double>(1, 1);
    const double cx = K.at<double>(0, 2), cy = K.at<double>(1, 2);
    const double *k = D.ptr<double>();
    for (int y = 0; y < size.height; ++y)
        for (int x = 0; x < size.width; ++x) {
            double az = ((size.width - 1) * 0.5 - x) / f;
            Vec3d d = r.t() * Vec3d(cos(az), sin(az), ((size.height - 1) * 0.5 - y) / f);
            // atan2 keeps working beyond 90 degrees, unlike cv::fisheye.
            double q = hypot(d[0], d[1]), t = atan2(q, d[2]), t2 = t * t;
            double td = t * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))));
            double u = cx + fx * td * d[0] / q, v = cy + fy * td * d[1] / q;
            bool ok = q > 0 && t <= thetaMax && u >= 0 && v >= 0 && u <= input.width - 1 &&
                      v <= input.height - 1;
            mx.at<float>(y, x) = ok ? float(u) : -10.f;
            my.at<float>(y, x) = ok ? float(v) : -10.f;
            valid.at<uchar>(y, x) = ok ? 255 : 0;
        }
    convertMaps(mx, my, m1, m2, CV_16SC2);
}

// Room for the search range below the image, and wrap the panorama at the back.
static void padTorus(const Mat &src, Mat &dst, int nd, int block) {
    Mat t;
    copyMakeBorder(src, t, block, nd + block, 0, 0, BORDER_CONSTANT, Scalar(0));
    copyMakeBorder(t, dst, 0, 0, block, block, BORDER_WRAP);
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
    Mat K, D, R, P, m1, m2, validB, validT;
    const string model = (string)fs["model"];
    const bool torus = model == "torus";
    if (torus) {
        readLens(fs, top ? "1" : "2", K, D, R);
    } else {
        fs[top ? "K1" : "K2"] >> K;
        fs[top ? "D1" : "D2"] >> D;
        fs[top ? "R1" : "R2"] >> R;
    }
    Size size;
    bool vertical = true;
    double shift = 0;
    if (torus) {
        const double f = width / (2 * CV_PI), baseline = (double)fs["baseline_m"];
        const double thetaMax = (double)fs["theta_max_deg"] * CV_PI / 180;
        if (!(baseline > 0 && baseline < 2))
            throw runtime_error("baseline_m must be in metres, between 0 and 2");
        if (!(thetaMax > CV_PI / 2) || thetaMax > CV_PI * 0.75)
            throw runtime_error("Torus mode needs lenses wider than 180 degrees");
        if (nd < 16 || nd % 16 || block < 5 || block % 2 == 0 || block > 51)
            throw runtime_error("Invalid matcher settings");
        size = Size(width, 2 * (int)ceil(f * tan(thetaMax - CV_PI / 2)) + 1);
        shift = -f * baseline;
        P = (Mat_<double>(3, 4) << f, 0, (size.width - 1) * 0.5, 0, 0, f, (size.height - 1) * 0.5,
             shift, 0, 0, 1, 0);
        torusMaps(K, D, R, input, size, f, thetaMax, m1, m2, validB);
        if (!top) {
            Mat Kt, Dt, Rt, unused1, unused2;
            readLens(fs, "1", Kt, Dt, Rt);
            torusMaps(Kt, Dt, Rt, input, size, f, thetaMax, unused1, unused2, validT);
        }
    } else {
        const double scale = double(width) / input.width;
        size = Size(width, cvRound(input.height * scale));
        if (abs(size.height - input.height * scale) > 1e-6)
            throw runtime_error("Choose a width that preserves the aspect ratio");

        Mat other;
        fs["P2"] >> P;
        fs["P1"] >> other;
        if (P.size() != Size(4, 3) || other.size() != P.size() ||
            norm(P.colRange(0, 3), other.colRange(0, 3), NORM_INF) > 1e-4)
            throw runtime_error("Need zero-disparity stereo calibration with matching intrinsics");
        P.rowRange(0, 2) *= scale;
        for (int i = 0; i < 2; ++i)
            P.at<double>(i, 2) += (scale - 1) * 0.5;
        vertical = abs(P.at<double>(1, 3)) > abs(P.at<double>(0, 3));
        shift = P.at<double>(vertical ? 1 : 0, 3);
        if (!isfinite(shift) || shift == 0 || nd < 16 || nd % 16 ||
            nd + block >= (vertical ? size.height : size.width) || block < 5 || block % 2 == 0 ||
            block > 51 || block >= min(size.width, size.height))
            throw runtime_error("Invalid projection or matcher settings for output size");

        // Build fixed-point maps once. Remap straight to processing resolution.
        if (model == "fisheye")
            fisheye::initUndistortRectifyMap(K, D, R, P.colRange(0, 3), size, CV_16SC2, m1, m2);
        else if (model == "pinhole")
            initUndistortRectifyMap(K, D, R, P.colRange(0, 3), size, CV_16SC2, m1, m2);
        else
            throw runtime_error("Unknown lens model");
    }
    // The rectified optical frame relative to the physical bottom optical frame.
    Mat rv;
    Rodrigues(R.t(), rv);
    double angle = norm(rv);
    rv *= angle > 0 ? sin(angle / 2) / angle : 0;
    cout << setprecision(12) << "{\"input\":[" << input.width << "," << input.height
         << "],\"width\":" << width << ",\"height\":" << size.height << ",\"intrinsics\":["
         << P.at<double>(0, 0) << "," << P.at<double>(1, 1) << "," << P.at<double>(0, 2) << ","
         << P.at<double>(1, 2) << "],\"rotation\":[" << rv.at<double>(0) << "," << rv.at<double>(1)
         << "," << rv.at<double>(2) << "," << cos(angle / 2) << "]"
         << (torus ? ",\"projection\":\"cylinder\"" : "") << "}" << endl;
    Ptr<StereoBM> bm;
    if (!top) bm = StereoBM::create(nd, block);
    // Something nearer than f*B/(nd-1) has no correct match and would get a random far distance.
    // Matching in both directions removes most of these.
    if (!top && torus) bm->setDisp12MaxDiff(1);
    Mat raw(input, CV_8UC3), upper(size, CV_8U), rect, gray, a, b, disp, aligned, rgb, depth,
        padB, padT;
    while (cin.read((char *)raw.data, raw.total() * 3)) {
        remap(raw, rect, m1, m2, INTER_LINEAR);
        cvtColor(rect, gray, COLOR_BGR2GRAY);
        if (top) {
            writeMat(gray);
        } else {
            if (!cin.read((char *)upper.data, upper.total())) return 1;
            if (torus) {
                padTorus(gray, padB, nd, block);
                padTorus(upper, padT, nd, block);
            } else {
                padB = gray;
                padT = upper;
            }
            orient(padB, b, vertical, shift);
            orient(padT, a, vertical, shift);
            bm->compute(b, a, disp);
            orient(disp, aligned, vertical, shift, true);
            if (torus) {
                aligned = aligned(Rect(Point(block, block), size));
                // Both lenses must see the point, otherwise the match is meaningless.
                for (int y = 0; y < size.height; ++y) {
                    auto row = aligned.ptr<short>(y);
                    for (int x = 0; x < size.width; ++x) {
                        int other = y + (row[x] + 8) / 16;
                        if (row[x] <= 0 || !validB.at<uchar>(y, x) || other >= size.height ||
                            !validT.at<uchar>(other, x))
                            row[x] = 0;
                    }
                }
            }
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
