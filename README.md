# Dot in the galaxy

![A spiral galaxy made of glowing strands, with one small orange star in its arm](stills/12-galaxy.jpg)

**We are just a dot in the galaxy.**

It's late in HSR Layout, Bengaluru. A woman is walking home alone, and something is behind her.

The street lamps die one by one. She walks faster. Then she runs. Tonight, this street is her whole universe.

Then we get too close. We fall into her hair, and the strands become the roots of a giant mushroom. One mushroom becomes an endless farm. The farm freezes over. The ice curves into a planet, and the planet shrinks to a point of light in a galaxy, its arms made of strands, like hair.

That point of light turns orange. It flickers, just like the lamp on her street.

All that fear, all that running. From here, it's one dot.

## The film

A 30-second psytrance horror film with sound, made entirely in code: 1920 × 1080, 24 fps, 720 frames.

- **No** AI video or image generators, stock footage, photos, downloaded 3D models or audio samples.
- **No Blender or game engine.** The renderer is written for this film in C++, on top of one open-source ray-tracing library, [Embree](https://github.com/RenderKit/embree).
- **The music is code too.** Python computes every kick, footstep, cricket and lamp buzz.

Directed by [Piyush Verma](https://github.com/builtbypiyush). Code written with Claude Opus 5.6.

This repo holds the code, the finished soundtrack ([`score.wav`](score.wav)) and stills. The film itself is not here.

## The film in 12 frames

| | | |
|---|---|---|
| ![The lane](stills/01-lane.jpg) | ![She stops](stills/02-stop.jpg) | ![The dark chases her](stills/03-lamps-die.jpg) |
| ![She runs](stills/04-run.jpg) | ![Into the hair](stills/05-hair.jpg) | ![Strands become cables](stills/06-cables.jpg) |
| ![The drop](stills/07-gills.jpg) | ![One mushroom](stills/08-mushroom.jpg) | ![An endless farm](stills/09-farm.jpg) |
| ![Frost takes it](stills/10-ice.jpg) | ![A frozen planet](stills/11-planet.jpg) | ![A galaxy of strands](stills/12-galaxy.jpg) |

## How it is made

1. **The beat runs everything.** At 144 BPM and 24 fps, one beat is exactly 10 frames. Dying lamps, the drop and the mushroom pulses land on beats, and her running steps land every three-quarters of a beat. The drop lands on frame 400 in both picture and sound.
2. **The walk starts from footprints.** A list says where and when each foot lands. The legs are solved from that, then hips, shoulders, arms and bag follow. This is what keeps the feet from sliding.
3. **The hair is simulated, then multiplied.** 460 guide hairs move with physics and carry about 30,000 strands. Her kurta is simulated cloth.
4. **The hair becomes the mushroom.** The cables at the end of the street and the roots after the drop share the same strand code. Ten black, silent frames sit between them.
5. **The street is ray traced twice**, up to the hair close-up. Two independent sets of samples are averaged, then noise is smoothed along edges, never across them.
6. **The grade comes last.** Glow, colour, grain and the dusty amber look are added in one finishing step.

## Rebuild it

You need Linux on an x86-64 CPU, g++ with OpenMP, ffmpeg, Python 3 with NumPy, SciPy and Numba, and [Embree 4.4](https://github.com/RenderKit/embree/releases) unpacked into `ext/embree`.

```bash
cd src && bash build.sh -DSB
mkdir -p ../out/final ../out/pass2 ../out/look && cd ../out

# quick look: every 4th frame, quarter size, no sound
../src/render 0 716 4 480 270 2 look
../src/post 480 270 look 0 720 4 | ffmpeg -f rawvideo -pix_fmt bgr24 -s 480x270 -r 6 -i - -pix_fmt yuv420p look.mp4

# the sound
python3 ../src/music.py score.wav

# the picture: first frame, end frame, step, width, height, samples, folder
../src/render 0 236 1 1920 1080 4 final
../src/render 236 318 1 1920 1080 5 final
../src/render 318 390 1 1920 1080 6 final
../src/render 400 716 1 1920 1080 5 final
PASS=1 ../src/render 0 330 1 1920 1080 4 pass2

# finish and join
PASS2=pass2 ../src/post 1920 1080 final 0 720 | ffmpeg -f rawvideo -pix_fmt bgr24 -s 1920x1080 -r 24 -i - \
  -i score.wav -c:v libx264 -crf 16 -pix_fmt yuv420p -c:a aac -b:a 320k -movflags +faststart film.mp4
```

- A full render takes roughly 5 hours on 2 CPU cores and does not use a graphics card.
- You can stop and restart it. Finished frames are skipped; delete a frame file to redo it.
- Frames 390 to 399 and 716 to 719 are missing on purpose. They are black in the film.
- After changing `human.h`, delete `out/sim.bin` so the walk, cloth and hair are solved again.
- `python3 ../src/check.py film.mp4` measures flashes, the black gap and sudden jumps. It also needs OpenCV.

## Where to change things

| To change | Open |
|---|---|
| Her walk, stop and run | footfall list, `initSteps()` in `human.h` (match the step times in `music.py`) |
| The lamps, and when each one dies | `LAMPS` in `common.h` (match the lamp times in `music.py`) |
| The street: houses, gates, trees, scooters | `lane.h` |
| The follower's camera | `camA.h` |
| Light and hair in the street | `sceneA.h` |
| Mushrooms, ice, planet, galaxy | `sceneB.h` |
| Strands shared by hair and roots | `micro.h` |
| Colour, glow and grain | `post.cpp` |
| Music and sound effects | `music.py` |

## Licence

[MIT](LICENSE)
