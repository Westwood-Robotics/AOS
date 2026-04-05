import os
import lcm
import time
import random
from playsound import playsound
from collections import defaultdict
from Startup.Subscriber.action_commands import action_commands_t


current_dir         = os.path.dirname(__name__)
bye_dir             = os.path.join(current_dir, "Files", "bye")
enjoy_dir           = os.path.join(current_dir, "Files", "enjoy")
greetings_dir       = os.path.join(current_dir, "Files", "greetings")
long_selfintro_dir  = os.path.join(current_dir, "Files", "long_selfintro")
my_bad_dir          = os.path.join(current_dir, "Files", "my_bad")
reply_dir           = os.path.join(current_dir, "Files", "reply")
roboto_dir          = os.path.join(current_dir, "Files", "roboto")
short_selfintro_dir = os.path.join(current_dir, "Files", "short_selfintro")

speech_buffer = {-1: None,  
                  0: None,
                 11: greetings_dir,
                 12: short_selfintro_dir,
                 13: roboto_dir,
                 14: bye_dir,
                 15: reply_dir,
                 16: enjoy_dir,
                 17: my_bad_dir,
                 18: long_selfintro_dir
                }


class AudioSubscriber:
    def __init__(self):
        self.files = defaultdict(int)
        for key in speech_buffer:
            if speech_buffer[key] is not None:
                self.files[key] = [f for f in os.listdir(speech_buffer[key])]
            else:
                self.files[key] = []

    def get_random_file(self, code):
        try:
            if self.files[code]:
                file = random.choice(self.files[code])
                self.files[code].remove(file)
                print(self.files[code])
                if not self.files[code]:
                    self.files[code] = [f for f in os.listdir(speech_buffer[code])]
                return file
            else:
                return None
        except Exception as e:
            print(f"Error getting files: {e}")
            return None

    def command_handler(self, channel, data):
        msg = action_commands_t().decode(data)
        command_code = msg.command_code
        delay_time = msg.utime / 1000
        print(command_code)

        audio_file = self.get_random_file(command_code)

        if audio_file is not None:
            audio_file = os.path.join(speech_buffer[command_code], audio_file)
            time.sleep(delay_time)
            self.play_audio(audio_file)

    @staticmethod
    def play_audio(file):
        try:
            playsound(file)
        except Exception as e:
            print(f"Error playing sound: {e}")


if __name__ == "__main__":
    a_subs = AudioSubscriber()
    #lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=1")
    lc = lcm.LCM()
    subscription = lc.subscribe("POSTURE", a_subs.command_handler)

    playsound(os.path.join(current_dir, "Files", "bootup", "1.mp3"))

    try:
        while True:
            lc.handle()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
