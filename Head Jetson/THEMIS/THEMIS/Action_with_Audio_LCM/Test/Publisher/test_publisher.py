from Test.Publisher.action_commands import action_commands_t
import lcm
import  os
import random
import time

lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=1")
# lc = lcm.LCM()

def publish_command():
    while True:
        command = int(input("Enter id: "))
        
        msg = action_commands_t()
        msg.command_code = command
        msg.utime = 1000

        lc.publish("POSTURE", msg.encode())
        print(f"Published command: {command}")

if __name__ == "__main__":
    publish_command()