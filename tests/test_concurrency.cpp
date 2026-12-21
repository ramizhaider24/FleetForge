#include <gtest/gtest.h>

#include <atomic>
#include <stdexcept>

#include "ff/batch.hpp"
#include "ff/threadpool.hpp"
using namespace ff;

TEST(ThreadPool, ReturnsResultsAndRunsAllTasks) {
  ThreadPool pool(4);
  std::vector<std::future<int>> f;
  for (int i = 0; i < 200; ++i) f.push_back(pool.submit([i] { return i * i; }));
  long sum = 0;
  for (auto& x : f) sum += x.get();
  EXPECT_EQ(sum, 2646700);  // sum of squares 0..199
}
TEST(ThreadPool, DestructorDrainsQueue) {
  std::atomic<int> done{0};
  {
    ThreadPool pool(2);
    for (int i = 0; i < 100; ++i) pool.submit([&done] { ++done; });
  }  // RAII: destructor must finish all queued work before joining
  EXPECT_EQ(done.load(), 100);
}
TEST(ThreadPool, PropagatesExceptionsThroughFutures) {
  ThreadPool pool(2);
  auto f = pool.submit([]() -> int { throw std::runtime_error("boom"); });
  EXPECT_THROW(f.get(), std::runtime_error);
  EXPECT_EQ(pool.submit([] { return 7; }).get(), 7);  // pool still usable
}
TEST(ThreadPool, ConcurrentSubmittersAreSafe) {
  ThreadPool pool(4);
  std::atomic<int> n{0};
  std::vector<std::thread> producers;
  for (int p = 0; p < 4; ++p)
    producers.emplace_back([&] {
      std::vector<std::future<void>> fs;
      for (int i = 0; i < 250; ++i) fs.push_back(pool.submit([&n] { ++n; }));
      for (auto& f : fs) f.get();
    });
  for (auto& t : producers) t.join();
  EXPECT_EQ(n.load(), 1000);
}
TEST(Batch, ParallelResultsIdenticalToSingleThreadedReference) {
  std::vector<SimConfig> cfgs;
  for (int s = 1; s <= 10; ++s) {
    SimConfig c;
    c.robots = 6;
    c.seed = s;
    c.ticks = 300;
    c.orderProb = 0.06;
    cfgs.push_back(c);
  }
  auto ref = runBatch(cfgs, 1), par = runBatch(cfgs, 6);
  ASSERT_EQ(ref.size(), par.size());
  for (size_t i = 0; i < ref.size(); ++i) {
    EXPECT_EQ(ref[i].cfg.seed, par[i].cfg.seed);  // input order preserved
    EXPECT_EQ(ref[i].metrics.ordersCompleted, par[i].metrics.ordersCompleted);
    EXPECT_EQ(ref[i].metrics.totalDistance, par[i].metrics.totalDistance);
    EXPECT_EQ(ref[i].metrics.nodesExpanded, par[i].metrics.nodesExpanded);
    EXPECT_EQ(ref[i].metrics.collisions, 0);
  }
}
