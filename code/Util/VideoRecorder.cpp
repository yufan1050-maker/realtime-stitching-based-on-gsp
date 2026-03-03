#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include "../Configure.h"
#include <queue>
#include <filesystem>

namespace fs = std::filesystem;

class VideoRecorder {
private:
    cv::VideoWriter writer;
    std::queue<cv::Mat> writeQueue;
    std::mutex mtx;
    std::condition_variable cv_var;
    std::thread writeThread;
    std::atomic<bool> isRunning{false};
    std::atomic<bool> isSaving{false}; // 控制是否存盘的开关
    std::string filename;
    double fps;
    std::string windowName;

    void processQueue() {
        while (isRunning || !writeQueue.empty()) {
            cv::Mat frame;
            {
                std::unique_lock<std::mutex> lock(mtx);
                cv_var.wait(lock, [this] { return !writeQueue.empty() || !isRunning; });  //我现在把钥匙交出来并去睡觉。除非队列里有新图了，或者你告诉我程序要退出了，否则不要叫醒我。一旦叫醒我，我会立刻抢回钥匙并准备干活。

                if (writeQueue.empty()) continue;
                frame = writeQueue.front();
                writeQueue.pop();
            }

            // 需求二：可选存盘逻辑
            if (isSaving && !frame.empty()) {
                if (!writer.isOpened()) {
                    int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
                    writer.open(filename, fourcc, fps, frame.size(), true);
                }
                writer.write(frame);
            } else if (!isSaving && writer.isOpened()) {
                // 如果用户中途关闭了存盘，可以选释放写入器
                writer.release();
            }
        }
        if (writer.isOpened()) writer.release();
    }

public:
    VideoRecorder(std::string name = "result.avi", double _fps = 25.0, std::string winName = "Stitched Result") 
        : filename(name), fps(_fps), windowName(winName) {
        start(); // 构造时启动线程
    }

    void isSave(){
        isSaving=!isSaving;
    }

    void start() {
        if (!isRunning) {
            isRunning = true;
            writeThread = std::thread(&VideoRecorder::processQueue, this);
        }
    }

    // --- 核心成员函数：决定是否存到本地 ---
    void toggleSaving(bool enable) {
        if (enable) {
            // 预创建文件夹
            fs::path p(filename);
            if (p.has_parent_path()) fs::create_directories(p.parent_path());
        }
        isSaving = enable;
        std::cout << (enable ? "saveVideo" : "dontSaveVideo") << std::endl;
    }

    // 接收拼接好的图片
    void addFrame(const cv::Mat& frame) {
        if (!isRunning || frame.empty()) return;
        {
            std::lock_guard<std::mutex> lock(mtx);
            writeQueue.push(frame.clone()); 
        }
        cv_var.notify_one();
    }

    void stop() {
        isRunning = false;
        cv_var.notify_all();
        if (writeThread.joinable()) writeThread.join();
    }

    ~VideoRecorder() { stop(); }
};