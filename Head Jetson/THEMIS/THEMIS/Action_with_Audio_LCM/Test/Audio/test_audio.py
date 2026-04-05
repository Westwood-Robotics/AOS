import os
import random
from playsound import playsound

if __name__ == "__main__":
    dir   = os.path.join(os.path.dirname(__name__), "Files", "enjoy")
    files = [f for f in os.listdir(dir)]
    file  = os.path.join(dir, random.choice(files))
    playsound(file)