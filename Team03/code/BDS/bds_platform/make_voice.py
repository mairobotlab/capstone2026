"""음성 파일 다시 만들기 (선택). 인터넷이 되는 컴퓨터에서 실행.
기본 음성(static/audio/*.wav)은 espeak-ng로 만든 기계음. 이 스크립트는 Microsoft Edge 음성(edge-tts)으로 mp3를 만든다.
  pip install edge-tts   (서버용 가상환경이 아니라 아무 파이썬에서나)
  python make_voice.py [음성 이름, 기본 ko-KR-InJoonNeural]
만들어진 mp3가 있으면 서버가 wav 대신 mp3를 재생한다.
"""
import asyncio, sys
from pathlib import Path
import edge_tts

VOICE = sys.argv[1] if len(sys.argv) > 1 else 'ko-KR-InJoonNeural'
OUT = Path(__file__).resolve().parent / 'static' / 'audio'

async def main():
    for name, text in [('balk', '보크'), ('suspect', '보크 의심')]:
        await edge_tts.Communicate(text, VOICE, rate='+0%').save(str(OUT / f'{name}.mp3'))
        print('만듦:', OUT / f'{name}.mp3')

asyncio.run(main())
