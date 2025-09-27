'''
    Sorry, currently there is only sound when running with sudo
'''

from time import sleep
from robot_hat import Music,TTS

music = Music()
tts = TTS()

manual = '''
Input key to call the function!
    q: Play background music
    1: Play Come and Get Love (Starlord)
    2: Play Timber (Pitbul & Kesha)
    3: Play We Are The Champions (Queen)
    4: Play Cruel Summer (Taylor Swift)
    t: Text to speak

    Ctrl^C: quit
'''

def main():
    print(manual)

    flag_bgm = False
    music.music_set_volume(20)
    tts.lang("en-US")


    while True:
        key = input()
        key = key.lower()
        if key == "q":
            flag_bgm = not flag_bgm
            if flag_bgm is True:
                music.music_play('./musics/sports-Ahjay_Stelino.mp3')
            else:
                music.music_stop()

        elif key == "1":
            music.sound_play('./musics/starlord.wav')
            sleep(0.05)
            music.sound_play('./sounds/sign.wav')
            sleep(0.5)

        elif key =="2":
            music.sound_play_threading('./musics/timber.wav')
            sleep(0.05)
            music.sound_play_threading('./sounds/sign.wav')
            sleep(0.5)

        elif key =="3":
            music.sound_play_threading('./musics/champions.wav')
            sleep(0.05)
            music.sound_play_threading('./sounds/sign.wav')
            sleep(0.5)

        elif key =="4":
            music.sound_play_threading('./musics/taylorswift.wav')
            sleep(0.05)
            music.sound_play_threading('./sounds/sign.wav')
            sleep(0.5)

        elif key == "t":
            words = "Hello"
            tts.say(words)

if __name__ == "__main__":
    main()