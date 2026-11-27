"""OFL 시험용 GPU 기록 (2026-11-15) -- 측정할 때만 켜고, 평소에는 아무 일도 하지 않는다.

이 프로그램(프로세스) 몫만 잰다. 같은 GPU 를 쓰는 다른 프로그램(선배 GR00T 등)은 섞이지 않는다.
  GPU Utilization = 이 프로세스가 GPU 에서 실행한 시간(CUDA 커널·복사 합) / 경과 시간
                    (torch.profiler 의 CUDA 기록. OFL-01·03 벤치 ofl_bench.py 와 같은 계산)
                    측정 구간 동안 PERIOD_S 마다 SAMPLE_S 씩 표본으로 기록한다 (기록을 끄고 합산하는 데 표본마다 약 0.2 s 걸려
                    길게 한 번에 재면 그동안 인식이 멈추므로). 값 = 표본들의 GPU 실행 시간 합 / 표본 시간 합.
  VRAM            = 측정 구간 동안 이 프로세스가 PyTorch 로 실제 쓴 GPU 메모리 최대값
                    (allocated = 모델+계산 중 데이터, reserved = PyTorch 가 잡아 둔 공간. CUDA 기본 공간 약 0.5 GB 는 제외)
사용: m = GpuMeter(); m.start(); 추론할 때마다 m.tick(); r = m.stop()   -- 모두 GPU 계산을 부르는 같은 스레드에서
표준 라이브러리 + torch 만 쓴다.
같은 파일을 smc3 /home/groot/yolo/ 와 로봇 ~/yolo/ros2_ws/src/yolo_detector/yolo_detector/ 에 둔다.
"""
import time

SAMPLE_S = 1.0
PERIOD_S = 3.0


def _cuda_us(prof):
    """한 표본의 CUDA 쪽 기록 시간 합 (us). kineto 원본을 바로 더한다 (events() 보다 약 10배 빠름, 값은 같음)."""
    try:
        tot = 0
        for e in prof.profiler.kineto_results.events():
            if 'CUDA' in str(e.device_type()):
                tot += e.duration_ns()
        return tot / 1e3
    except Exception:                                       # noqa: BLE001  다른 torch 판
        return sum(e.time_range.elapsed_us() for e in prof.events()
                   if str(getattr(e, 'device_type', '')).endswith('CUDA'))


class GpuMeter:
    def __init__(self, sample_s=SAMPLE_S, period_s=PERIOD_S):
        self.sample_s, self.period_s = float(sample_s), float(period_s)
        self._on = False
        self._prof = None

    @property
    def running(self):
        return self._on

    def start(self):
        import torch
        if self._on or not torch.cuda.is_available():
            return False
        torch.cuda.synchronize()
        torch.cuda.reset_peak_memory_stats()
        self._on = True
        self._wall0 = time.time()
        self._mono0 = time.perf_counter()
        self._busy_us = 0.0
        self._sampled = 0.0
        self._samples = 0
        self._stop_s = 0.0
        self._next = self._mono0                 # 첫 표본은 바로
        return True

    def _begin(self, now):
        from torch.profiler import profile, ProfilerActivity
        p = profile(activities=[ProfilerActivity.CUDA])
        p.start()
        self._prof, self._t_on = p, now

    def _end(self):
        import torch
        torch.cuda.synchronize()
        t1 = time.perf_counter()
        p, self._prof = self._prof, None
        p.stop()
        self._busy_us += _cuda_us(p)
        self._sampled += t1 - self._t_on
        self._samples += 1
        self._stop_s = max(self._stop_s, time.perf_counter() - t1)
        self._next = self._t_on + self.period_s

    def tick(self):
        """추론 한 번마다 부른다: 표본 시간이 되면 켜고, SAMPLE_S 가 지나면 끄고 더한다."""
        if not self._on:
            return
        now = time.perf_counter()
        if self._prof is None:
            if now >= self._next:
                self._begin(now)
        elif now - self._t_on >= self.sample_s:
            self._end()

    def stop(self):
        import torch
        if not self._on:
            return None
        if self._prof is not None:
            self._end()
        self._on = False
        sec = time.perf_counter() - self._mono0
        return {'t_start': round(self._wall0, 3), 't_end': round(time.time(), 3), 'sec': round(sec, 3),
                'sampled_sec': round(self._sampled, 3), 'samples': self._samples,
                'sample_s': self.sample_s, 'period_s': self.period_s,
                'gpu_busy_ms': round(self._busy_us / 1e3, 1),
                'gpu_util_pct': round(100.0 * self._busy_us / 1e6 / self._sampled, 2) if self._sampled > 0 else None,
                'vram_alloc_max_mb': round(torch.cuda.max_memory_allocated() / 2 ** 20, 1),
                'vram_reserved_max_mb': round(torch.cuda.max_memory_reserved() / 2 ** 20, 1),
                'max_stop_s': round(self._stop_s, 3)}
