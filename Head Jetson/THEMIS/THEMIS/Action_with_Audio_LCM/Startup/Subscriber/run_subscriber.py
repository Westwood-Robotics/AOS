import os
import lcm
import time
import random
import threading  # 引入线程处理阻塞
from playsound import playsound
from collections import defaultdict
from Startup.Subscriber.action_commands import action_commands_t


current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.join(current_dir, "..", "..")  # 上跳两级
project_root = os.path.abspath(project_root)

bye_dir             = os.path.join(project_root, "Files", "bye")
enjoy_dir           = os.path.join(project_root, "Files", "enjoy")
greetings_dir       = os.path.join(project_root, "Files", "greetings")
long_selfintro_dir  = os.path.join(project_root, "Files", "long_selfintro")
my_bad_dir          = os.path.join(project_root, "Files", "my_bad")
reply_dir           = os.path.join(project_root, "Files", "reply")
roboto_dir          = os.path.join(project_root, "Files", "roboto")
short_selfintro_dir = os.path.join(project_root, "Files", "short_selfintro")
lowpower_dir        = os.path.join(project_root, "Files", "lowpower")
bearhot_dir         = os.path.join(project_root, "Files", "bearhot")

speech_buffer = {-1: lowpower_dir,
                  0: None,
                 11: greetings_dir,
                 12: short_selfintro_dir,
                 13: roboto_dir,
                 14: bye_dir,
                 15: reply_dir,
                 16: enjoy_dir,
                 17: my_bad_dir,
                 18: long_selfintro_dir,
                 -3: bearhot_dir,
                 -2: lowpower_dir
                }

class AudioSubscriber:
    def __init__(self):
        # 修改为 list 以便存储文件列表
        self.files = defaultdict(list)
        self.is_playing = False  # 播放状态锁
        
        for key in speech_buffer:
            if speech_buffer[key] is not None:
                if os.path.exists(speech_buffer[key]):
                    self.files[key] = [f for f in os.listdir(speech_buffer[key])]
                    print(f"Code {key}: 找到 {len(self.files[key])} 个文件")
                else:
                    print(f"警告: 路径不存在 {speech_buffer[key]}")
            else:
                self.files[key] = []

    def get_random_file(self, code):
        try:
            if self.files[code]:
                file = random.choice(self.files[code])
                # 如果不需要去重，可以注释掉下面这行
                # self.files[code].remove(file)
                if not self.files[code]:
                    self.files[code] = [f for f in os.listdir(speech_buffer[code])]
                return file
            else:
                return None
        except Exception as e:
            print(f"Error getting files: {e}")
            return None

    def _threaded_play(self, file_path, delay):
        """ 后台线程：负责延时并播放 """
        try:
            self.is_playing = True
            if delay > 0:
                time.sleep(delay)
            playsound(file_path)
        except Exception as e:
            print(f"Playing Error: {e}")
        finally:
            self.is_playing = False

    def command_handler(self, channel, data):
        msg = action_commands_t().decode(data)
        command_code = msg.command_code
        delay_time = msg.utime / 1000

        print(msg.command_code)
        
        # 解决延迟的核心：如果当前正在播放，则直接忽略新来的指令
        # 这样就不会在后台缓冲区里堆积消息
        if self.is_playing:
            return

        audio_file = self.get_random_file(command_code)

        if audio_file is not None:
            audio_file_path = os.path.join(speech_buffer[command_code], audio_file)
            # 开启线程播放，主线程立即返回继续 handle()
            threading.Thread(target=self._threaded_play, args=(audio_file_path, delay_time), daemon=True).start()

    @staticmethod
    def play_audio(file):
        try:
            playsound(file)
        except Exception as e:
            print(f"Error playing sound: {e}")


if __name__ == "__main__":
    a_subs = AudioSubscriber()
    lc = lcm.LCM()
    subscription = lc.subscribe("POSTURE", a_subs.command_handler)

    # 开机音
    boot_path = os.path.join(project_root, "Files", "bootup", "1.mp3")
    if os.path.exists(boot_path):
        threading.Thread(target=playsound, args=(boot_path,), daemon=True).start()

    print("Audio Subscriber is running...")
    try:
        while True:
            lc.handle()
    except KeyboardInterrupt:
        pass
