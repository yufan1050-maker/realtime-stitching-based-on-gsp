#include "./Configure.h"
#include "./Feature/MultiImages.h"
#include "./Stitching/NISwGSP_Stitching.h"
#include "./Util/VideoRecorder.cpp"
#include <condition_variable>
#include <iostream>
#include <numeric>
#include <optional>

// 队列与锁
std::queue<CameraFrame> displayQueue;
std::queue<CameraFrame> stitchQueue;
std::queue<cv::Mat> previewQueue;
std::queue<cv::Mat> recordQueue;
std::mutex mtxRecord;
std::mutex mtxPreview;
std::mutex mtxDisplay;
std::mutex mtxStitch;
std::condition_variable cvRecord;
// 条件变量：用于唤醒拼接线程
std::condition_variable cvStitch;
                          
// 控制变量
std::atomic<bool> isRunning{true};

std::queue<CameraFrame> frameBuffer; // 存放待处理帧的队列
std::mutex mtx;                      // 保证队列线程安全

std::atomic<bool> keepDisplaying{true};
vector<vector<Point2>> original_vertices;

int have_read_mesh = 0;                  // 初始化为0
std::optional<MultiImages> multi_images; // ① 只定义，不构造
std::optional<NISwGSP_Stitching> niswgsp;
std::optional<VideoRecorder> video_recorder;
cv::Size frameSize(1280, 720);   // 假设视频分辨率为1280x720
int isInitialFrameFrenquncy = 0; // 单次初始化帧率
cv::TickMeter tmInitFrameFrenquncy;
vector<double> totalTimeForInitFrameFrenquncy = {};
double initialFrameFrenquncy = 20;
void recordThread() {
  std::unique_ptr<cv::VideoWriter> writer; // 初始为空
               
  std::vector<cv::Mat> localBatch;
  localBatch.reserve(RECORD_Q_MAX);
  cv::Size actualSize1(1920, 1080); // 目标尺寸，必须是偶数
  while (isRunning) {
    {
      std::unique_lock<std::mutex> lock(mtxRecord);

      cvRecord.wait(lock, [&] {
        return recordQueue.size() >= RECORD_Q_MAX || !isRunning;
      });

      if (!isRunning && recordQueue.empty())
        break;
      if (!writer) {    
        // 以第一帧的实际尺寸作为视频标准
        int safeWidth = recordQueue.front().cols & ~1; // 位运算，快速取偶数
        int safeHeight = recordQueue.front().rows & ~1;
        cv::Size actualSize(safeWidth, safeHeight);
        actualSize1 = actualSize;
        writer = std::make_unique<cv::VideoWriter>(
            "out.mp4",
            0, // 0 代表不使用任何编码器（Raw Video）
            initialFrameFrenquncy, actualSize, true);

        if (!writer->isOpened()) {
          std::cerr << "Failed to initialize VideoWriter with size: "
                    << actualSize << std::endl;
          std::cerr << "Failed to initialize VideoWriter with size: "
                    << initialFrameFrenquncy << std::endl;
          std::cerr << "Could not open VideoWriter!" << std::endl;
          return;
        }
        std::cout << "VideoWriter initialized with size: " << actualSize
                  << std::endl;
      }
      // 🔥 核心：整批 swap，O(1)
      while (!recordQueue.empty()) {
        localBatch.emplace_back(std::move(recordQueue.front()));
        recordQueue.pop();
      }
      // Sleep(10000); // 模拟处理时间，实际中可能不需要
    } // 🔓 立刻解锁（极短）

    // 🐢 慢操作：写视频（不持锁）
    for (auto &f : localBatch) {
      cv::Mat finalFrame = f;
      if (f.size() != actualSize1) {
        // 这步非常关键！它保证了传入 write 的 Mat 永远符合编码器要求
        cv::resize(f, finalFrame, actualSize1);
      }

      if (f.channels() == 4) {
        // Sleep(5000);
        cv::cvtColor(f, finalFrame, cv::COLOR_BGRA2BGR);
      }

      // 确保深度是 8-bit (CV_8U)
      if (finalFrame.depth() != CV_8U) {
        // Sleep(5000);
        finalFrame.convertTo(finalFrame, CV_8U);
      }
      writer->write(finalFrame);
    }

    localBatch.clear();
  }
  std::cerr << "成功录入视频" << std::endl;
  std::cerr << "frenquncy: " << initialFrameFrenquncy << std::endl;
  std::cerr << "size:" << actualSize1 << std::endl;
  writer->release();
}

double calculateTrimmedFPS(std::vector<double> &timings) {
  if (timings.empty())
    return 25.0;

  double meanMs;
  if (timings.size() < 5) {
    meanMs =
        std::accumulate(timings.begin(), timings.end(), 0.0) / timings.size();
  } else {
    std::sort(timings.begin(), timings.end());

    // 剔除两端各 10% 的离群值
    int trimCount = static_cast<int>(timings.size() * 0.1);
    double sum = 0;
    int count = 0;
    for (int i = trimCount; i < (int)timings.size() - trimCount; ++i) {
      sum += timings[i];
      count++;
    }
    meanMs = sum / count;
  }

  // 防止除以 0 导致溢出
  if (meanMs <= 0)
    return 25.0;

  // 直接计算浮点 FPS
  double fps = 1000.0 / meanMs;

  std::cout << "Calculated precise FPS: " << fps << std::endl;

  // 依然建议做一个合理的范围限制 (例如 0.1 到 120.0)
  return std::max(0.1, std::min(fps, 120.0));
}
void videoStitch(CameraFrame cameraFrame) {
  tmInitFrameFrenquncy.reset(); // 归零，清空之前所有帧的记录
  tmInitFrameFrenquncy.start();
  // video_recorder.emplace(outputVideoPath,25);

  Mat blend_linear; // Matrix（矩阵）opencv的
  if (have_read_mesh == 0) {
    multi_images.emplace(cameraFrame, LINES_FILTER_WIDTH,
                         LINES_FILTER_LENGTH); //./input-data/part1/case1/0
    /* 2D */
    niswgsp.emplace(
        *multi_images); // 就是给NISwGSP和MeshOptimization里面给了MultiImage的对象可以调用
    niswgsp->setWeightToAlignmentTerm(1);
    niswgsp->setWeightToLocalSimilarityTerm(0.75);
    niswgsp->setWeightToGlobalSimilarityTerm(
        6, 20, GLOBAL_ROTATION_2D_METHOD); // beta  gamma
    niswgsp->setWeightToContentPreservingTerm(1.5);
  } else {
    multi_images->updateFrame(cameraFrame);
  }
  switch (RUN_TYPE) {
  case TYPE::GES_GSP:
    blend_linear = niswgsp->solve_content(BLEND_LINEAR, original_vertices);
    break;
  case TYPE::GSP:
    cv::TickMeter tm;
    tm.start();
    blend_linear = niswgsp->solve(
        BLEND_LINEAR,
        original_vertices); // 整个videoStitching消耗60-70ms 这里消耗大概30-40ms
    tm.stop();
    cout << "NISwGSP_Stitching::solve for for  consumption of time :"
         << tm.getTimeMilli() << endl;
    break;
  }

  {
    std::lock_guard<std::mutex> lock(mtxPreview);
    if (previewQueue.size() > 1)
      previewQueue.pop();
    previewQueue.push(blend_linear.clone());
  }
  {
    std::lock_guard<std::mutex> lock(mtxRecord);
    if (isInitialFrameFrenquncy == 0) {
      tmInitFrameFrenquncy.stop();
      totalTimeForInitFrameFrenquncy.push_back(
          tmInitFrameFrenquncy.getTimeMilli());
    }
    if (recordQueue.size() > RECORD_Q_MAX) {
      if (isInitialFrameFrenquncy == 0) {
        initialFrameFrenquncy =
            calculateTrimmedFPS(totalTimeForInitFrameFrenquncy);
        isInitialFrameFrenquncy = 1;
      }
      cvRecord.notify_one();
    }
    recordQueue.push(blend_linear.clone());
  }

  // cv::imshow("preview",blend_linear); //这两块花费时间约占百分之35
  // cv::waitKey(1);

  // video_recorder->recordFrame(blend_linear);

  // niswgsp->writeImage(blend_linear, cnt,
  // BLENDING_METHODS_NAME[BLEND_LINEAR]);
  //  if(RUN_WAY==0){
  //  niswgsp->assessment(original_vertices);
  //  }
  have_read_mesh = 0;
  // video_recorder->finish();
}

void stitchThreadFunc() {
  while (isRunning) {
    CameraFrame task;
    {
      std::unique_lock<std::mutex> lock(mtxStitch);
      // wait 会自动解锁并休眠，直到被 notify 且 lambda 条件成立
      cvStitch.wait(lock, [] { return !stitchQueue.empty() || !isRunning; });

      if (!isRunning && stitchQueue.empty())
        break;

      task = stitchQueue.front();
      stitchQueue.pop();
    }
    cv::TickMeter tm;
    tm.start();
    videoStitch(task);
    tm.stop();
    cout << "videoStitch for for  consumption of time :" << tm.getTimeMilli()
         << endl;

    // 在锁外执行耗时的拼接，此时采集线程可以继续 push
  }
  std::cout << "拼接线程已安全退出" << std::endl;
}

void captureThread() {
  cv::VideoCapture cap1(1);
  cv::VideoCapture cap2(2);

  while (isRunning) {
    CameraFrame cf;
    if (cap1.read(cf.img[1]) && cap2.read(cf.img[0])) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      // 1. 分发给显示队列 (尽量轻量)
      {
        std::lock_guard<std::mutex> lock(mtxDisplay);
        if (displayQueue.size() > 1)
          displayQueue.pop();
        displayQueue.push(cf); // 直接推入，主线程imshow用
      }

      // 2. 分发给拼接队列 (深拷贝)
      {
        std::lock_guard<std::mutex> lock(mtxStitch);
        CameraFrame stitchTask;
        stitchTask.deepCopyFrom(cf);

        if (stitchQueue.size() > 10)
          stitchQueue.pop(); // 限制积压
        stitchQueue.push(stitchTask);
      }
      // 3. 通知拼接线程：有新货了！
      cvStitch.notify_one();
    }
  }
}

int main() {
  // 启动线程
  std::thread tCap(captureThread);
  std::thread tStitch(stitchThreadFunc);
  std::thread tRecord(recordThread);
  cv::namedWindow("Camera 1");
  cv::namedWindow("Camera 2");

  while (isRunning) {
    CameraFrame currentTask;
    bool hasData = false;

    // 快速取出显示帧
    {
      std::lock_guard<std::mutex> lock(mtxDisplay);
      if (!displayQueue.empty()) {
        currentTask = displayQueue.front();
        displayQueue.pop();
        hasData = true;
      }
    }

    cv::Mat preview;
    {
      std::lock_guard<std::mutex> lock(mtxPreview);
      if (!previewQueue.empty()) {
        preview = previewQueue.front();
        previewQueue.pop();
      }
    }
    if (!preview.empty()) {
      cv::imshow("preview", preview);
    }

    if (hasData) {
      cv::imshow("Camera 1", currentTask.img[0]);
      cv::imshow("Camera 2", currentTask.img[1]);
    }

    int key = cv::waitKey(1);
    if (key == 27) { // ESC 退出
      isRunning = false;
      cvStitch.notify_all(); // 确保唤醒并关闭拼接线程
      cvRecord.notify_all(); // 确保唤醒并关闭录制线程
    }
  }

  if (tCap.joinable())
    tCap.join();
  if (tStitch.joinable())
    tStitch.join();
  if (tRecord.joinable())
    tRecord.join();

  return 0;
}
