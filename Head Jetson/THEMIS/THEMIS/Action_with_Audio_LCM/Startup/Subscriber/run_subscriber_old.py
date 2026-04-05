import os
import lcm
import time
import random
from playsound import playsound
from Startup.Subscriber.action_commands import action_commands_t


current_dir            = os.path.dirname(__name__)
enjoy_dir              = os.path.join(current_dir, "Files", "enjoy")
hello_self_intro_dir   = os.path.join(current_dir, "Files", "hello_self_intro")
jokes_dir              = os.path.join(current_dir, "Files", "jokes")
meet_me_dir            = os.path.join(current_dir, "Files", "meet_me")
thanks_for_waiting_dir = os.path.join(current_dir, "Files", "thanks_for_waiting")
welcome_dir            = os.path.join(current_dir, "Files", "welcome")
coffee_tea_dir         = os.path.join(current_dir, "Files", "coffee_tea")

speech_buffer = {-1:  None,  
                  0:  None,
                  1:  enjoy_dir,
                  17: hello_self_intro_dir,
                  19: jokes_dir,
                  4:  meet_me_dir,
                  17: thanks_for_waiting_dir,
                  18: welcome_dir,
                  19: coffee_tea_dir
                }

def get_random_file(path):
    try:
        files = [f for f in os.listdir(path)]
        if not files:
            return None
        return random.choice(files) 
    except OSError as e:
        print(f"Error accessing folder {path}: {e}")
        return None

def play_audio(file):
    try:
        playsound(file)
    except Exception as e:
        print(f"Error playing sound: {e}")

def command_handler(channel, data):
    msg = action_commands_t().decode(data)
    command_code = msg.command_code
    audio_file_dir = speech_buffer[command_code]
    if audio_file_dir is not None:
        audio_file = get_random_file(audio_file_dir)
        if audio_file is not None:
            audio_file = os.path.join(audio_file_dir, audio_file)
            play_audio(audio_file)


if __name__ == "__main__":
    # lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=1")
    lc = lcm.LCM()
    subscription = lc.subscribe("POSTURE", command_handler)

    playsound(os.path.join(current_dir, "Files", "bootup", "1.mp3"))

    try:
        while True:
            lc.handle()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass