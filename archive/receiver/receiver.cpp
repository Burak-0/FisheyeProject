#include <zmq.hpp>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <vector>
#include <iterator>
#include <math>
#include <string>

#pragma pack(push, 1)
struct Header {
    double   sim_stamp;
    double   wall;
    uint32_t w, h, cam_id;
};
#pragma pack(pop)
static_assert(sizeof(Header) == 28, "header size mismatch");

int main(int argc, char** argv) {
    const char* ip = argc > 1 ? argv[1] : "192.168.1.X";
    std::string addr = std::string("tcp://") + ip + ":5555";

    zmq::context_t ctx(1);
    zmq::socket_t sock(ctx, zmq::socket_type::sub);
    sock.set(zmq::sockopt::rcvhwm, 2);
    sock.set(zmq::sockopt::subscribe, "");
    sock.connect(addr);
    cv::Mat latest[2];
    double  stamp[2] = {-1, -1};
    int     count[2] = {0, 0};

    while (true) {
        std::vector<zmq::message_t> parts;
        auto n = zmq::recv_multipart(sock, std::back_inserter(parts));
        if (!n) { std::fprintf(stderr, "recv failed\n"); continue; }

        std::fprintf(stderr, "parts=%zu", parts.size());
        for (auto& p : parts) std::fprintf(stderr, " [%zu]", p.size());
        std::fprintf(stderr, "\n");

        if (parts.size() != 2 || parts[0].size() != sizeof(Header)
            || parts[1].size() == 0) continue;

        Header h;
        std::memcpy(&h, parts[0].data(), sizeof(h));

        std::vector<uchar> buf((uchar*)parts[1].data(),
                               (uchar*)parts[1].data() + parts[1].size());
        cv::Mat frame = cv::imdecode(buf, cv::IMREAD_COLOR);
        if (frame.empty()) { std::fprintf(stderr, "decode failed\n"); continue; }
                if (h.cam_id > 1) continue;
        latest[h.cam_id] = frame;
        stamp[h.cam_id]  = h.sim_stamp;

        if (++count[h.cam_id] % 30 == 0)   // save a frame now and then, not every frame
            cv::imwrite("cam" + std::to_string(h.cam_id) + ".jpg", frame);

        // both cameras updated on the same sim tick -> stamps match
        if (stamp[0] >= 0 && stamp[1] >= 0 && std::fabs(stamp[0] - stamp[1]) < 0.01) {
            // latest[0] and latest[1] are a stereo pair: process them here
        }

        double now = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::printf("cam %u %ux%u latency~%.0f ms\n",
                    h.cam_id, h.w, h.h, (now - h.wall) * 1000.0);
        cv::imwrite("frame.jpg", frame);
    }
    return 0;
}
