"""마이크 녹음 + 한국어 STT (faster-whisper). ROS 없이 단독 실행 가능.

단독 테스트:  ros2 run vicpinky_voice stt_test
마이크 목록:  ros2 run vicpinky_voice stt_test --list
"""
import argparse
import collections
import queue
import time

import numpy as np
import sounddevice as sd
from faster_whisper import WhisperModel

SR = 16000          # Whisper 입력 샘플레이트
BLOCK = 480         # 30 ms

# 이동 명령에 나올 단어를 미리 알려 주면 인식이 좋아진다
DEFAULT_PROMPT = '핑키야, A구역으로 가. B구역으로 가. 대기 위치로 가. 충전하러 가. 멈춰.'

# 조용할 때 Whisper가 지어내는 대표 문장들
HALLUCINATIONS = ('시청해주셔서', '구독', '좋아요', 'MBC 뉴스', '자막')


class Recorder:
    """소리가 나면 녹음을 시작하고, 조용해지면 끝낸다."""

    def __init__(self, device=None, start_ratio=3.0, min_rms=0.01,
                 silence_sec=0.8, max_sec=8.0, preroll_sec=0.3):
        self.start_ratio = start_ratio
        self.min_rms = min_rms
        self.silence_blocks = int(silence_sec * SR / BLOCK)
        self.max_blocks = int(max_sec * SR / BLOCK)
        self.preroll = collections.deque(maxlen=int(preroll_sec * SR / BLOCK))
        self.threshold = min_rms
        self.q = queue.Queue()
        # USB 마이크를 hw 장치로 직접 열면 16 kHz를 지원하지 않을 수 있다.
        # 그때는 마이크 기본 샘플레이트로 열고 16 kHz로 바꿔서 쓴다.
        try:
            sd.check_input_settings(device=device, channels=1, samplerate=SR)
            self.in_sr = SR
        except Exception:
            self.in_sr = int(sd.query_devices(device, 'input')['default_samplerate'])
        in_block = int(round(BLOCK * self.in_sr / SR))
        self._x_in = np.linspace(0.0, 1.0, in_block, endpoint=False)
        self._x_out = np.linspace(0.0, 1.0, BLOCK, endpoint=False)
        self.stream = sd.InputStream(samplerate=self.in_sr, channels=1, dtype='float32',
                                     blocksize=in_block, device=device,
                                     callback=self._cb)
        self.stream.start()

    def _cb(self, indata, frames, t, status):
        x = indata[:, 0]
        if self.in_sr != SR:
            x = np.interp(self._x_out, self._x_in, x).astype(np.float32)
        self.q.put(x.copy())

    def _clear(self):
        while not self.q.empty():
            self.q.get_nowait()

    @staticmethod
    def _rms(x):
        return float(np.sqrt(np.mean(x * x)))

    def calibrate(self, sec=1.0):
        """주변 소음을 재서 시작 기준을 정한다. 이때는 말하지 않는다."""
        self._clear()
        n = int(sec * SR / BLOCK)
        levels = [self._rms(self.q.get()) for _ in range(n)]
        self.threshold = max(self.min_rms, float(np.median(levels)) * self.start_ratio)
        return self.threshold

    def listen(self, stop=lambda: False):
        """한 문장을 녹음해 float32 배열로 돌려준다. stop()이 True면 None."""
        self._clear()
        self.preroll.clear()
        # 1) 소리가 날 때까지 기다림
        while not stop():
            try:
                b = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            if self._rms(b) > self.threshold:
                chunks = list(self.preroll) + [b]
                break
            self.preroll.append(b)
        else:
            return None
        # 2) 조용해질 때까지 녹음
        quiet = 0
        while len(chunks) < self.max_blocks and not stop():
            b = self.q.get()
            chunks.append(b)
            quiet = quiet + 1 if self._rms(b) < self.threshold else 0
            if quiet >= self.silence_blocks:
                break
        return np.concatenate(chunks)

    def close(self):
        self.stream.stop()
        self.stream.close()


class Transcriber:
    def __init__(self, model='small', device='cpu', compute_type='int8',
                 language='ko', prompt=DEFAULT_PROMPT):
        self.model = WhisperModel(model, device=device, compute_type=compute_type)
        self.language = language
        self.prompt = prompt or None

    def __call__(self, audio):
        if audio is None or len(audio) < 0.3 * SR:
            return ''
        segments, _ = self.model.transcribe(
            audio, language=self.language, beam_size=1,
            initial_prompt=self.prompt, condition_on_previous_text=False,
            vad_filter=True)
        text = ''.join(s.text for s in segments).strip()
        if any(h in text for h in HALLUCINATIONS):
            return ''
        return text


def main():
    ap = argparse.ArgumentParser(description='한국어 STT 단독 테스트')
    ap.add_argument('--list', action='store_true', help='마이크 목록 보기')
    ap.add_argument('--mic', type=int, default=None, help='마이크 번호 (--list 참고)')
    ap.add_argument('--model', default='small', help='tiny / base / small / medium')
    args = ap.parse_args()

    if args.list:
        print(sd.query_devices())
        return

    print(f'모델 불러오는 중: {args.model} (처음 한 번은 다운로드합니다)')
    stt = Transcriber(model=args.model)
    rec = Recorder(device=args.mic)
    print(f'마이크 샘플레이트: {rec.in_sr} Hz' + ('' if rec.in_sr == SR else f' → {SR} Hz로 변환'))
    print('주변 소음 측정 중... 1초간 조용히 해 주세요')
    print(f'시작 기준 RMS = {rec.calibrate():.4f}')
    print('말해 보세요. 끝내려면 Ctrl+C')
    try:
        while True:
            audio = rec.listen()
            t0 = time.time()
            text = stt(audio)
            dt = time.time() - t0
            print(f'[{len(audio) / SR:.1f}s 녹음, {dt:.1f}s 변환] {text or "(인식 안 됨)"}')
    except KeyboardInterrupt:
        pass
    finally:
        rec.close()


if __name__ == '__main__':
    main()
