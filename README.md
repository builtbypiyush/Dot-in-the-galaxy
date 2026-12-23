# Dot in the galaxy: a 30 s film, all code

1920x1080, 24 fps, 720 frames, 144 BPM (10 frames a beat). Drop at frame 400 (0:16.67).
No footage, no samples, no outside models. Every shape, texture and sound is computed.

## Files (src/)
| File | What it holds |
|---|---|
| common.h | maths, noise, lamp positions, flicker, colours |
| human.h | the woman: footfall list, leg solve, clothes, hair simulation, story timeline |
| lane.h | the bylane: walls, gates, trees, scooters, wires |
| camA.h | follower camera, frames 0-389 |
| micro.h | the strands shared by the hair and the mushroom roots |
| rt.h | ray tracing helpers (Embree) |
| sceneA.h | lighting and render of the street and hair, frames 0-389 |
| sceneB.h | mushrooms, ice, planet, galaxy, frames 400-715 |
| main.cpp | renderer |
| post.cpp | glow, colour grade, grain |
| music.py | the whole score and all sound effects, writes score.wav |
| check.py | measures flashes, black gap and jumps in a finished MP4 |

## Rebuild
Needs Linux, g++ (C++17, OpenMP), ffmpeg, Python 3 with numpy, scipy, numba, and Embree 4.4
(https://github.com/RenderKit/embree/releases) unpacked into ext/embree.

    cd src && bash build.sh -DSB
    mkdir -p ../out/final ../out/pass2 && cd ../out
    python3 ../src/music.py score.wav                       # sound, writes score.wav
    ../src/render 0 236 1 1920 1080 4 final       # first last step width height samples folder
    ../src/render 236 318 1 1920 1080 5 final
    ../src/render 318 390 1 1920 1080 6 final
    ../src/render 400 716 1 1920 1080 5 final     # 390-399 and 716-719 are black by design
    PASS=1 ../src/render 0 330 1 1920 1080 4 pass2  # second, independent pass that cleans the street
    PASS2=pass2 ../src/post 1920 1080 final 0 720 | ffmpeg -f rawvideo -pix_fmt bgr24 -s 1920x1080 -r 24 -i - \
      -i score.wav -c:v libx264 -crf 16 -pix_fmt yuv420p -c:a aac -b:a 320k -movflags +faststart film.mp4

Rendering resumes where it stopped: finished frames are skipped. Delete a frame file to redo it.
After changing human.h, delete out/sim.bin so the walk, cloth and hair are solved again.
For a quick look: `../src/render 0 716 4 480 270 2 look`.

## Where to change things
- Walk, stop, run: footfall list and `keys()` at the top of human.h
- Lamps and which die when: `LAMPS` in common.h
- Camera: camA.h (street), `cam*` functions in sceneB.h (after the drop)
- Colour: post.cpp

## Speed
About 4.5 hours for everything on 2 processor cores. It scales with cores; no graphics card is used.
