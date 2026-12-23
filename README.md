# Dot in the galaxy

![A giant glowing mushroom standing on a skirt of roots, with more mushrooms behind it](stills/08-mushroom.jpg)

A woman walks home through the bylanes of HSR Layout, Bengaluru. Something follows her, and we are its eyes. She runs. The camera goes into her hair and comes out in another galaxy.

A 30-second psytrance horror film with sound, made entirely in code: 1920 × 1080, 24 fps, 720 frames.

- **No** AI video or image generators, stock footage, photos, downloaded 3D models or audio samples.
- **No Blender or game engine.** The renderer is written for this film in C++, on top of one open-source ray-tracing library, [Embree](https://github.com/RenderKit/embree).
- **The music is code too.** Python computes every kick, footstep, cricket and lamp buzz.

Directed by [Piyush Verma](https://github.com/builtbypiyush). Code written with Claude Opus 5.6.

This repo holds the code, the finished soundtrack ([`score.wav`](score.wav)) and stills. The film itself is not here.

## The film in 12 frames

| | | |
|---|---|---|
| ![The lane](stills/01-lane.jpg) 0:00 The lane | ![She stops](stills/02-stop.jpg) 0:05 She stops | ![The dark chases her](stills/03-lamps-die.jpg) 0:08 The dark chases her |
| ![She runs](stills/04-run.jpg) 0:12 She runs | ![Into the hair](stills/05-hair.jpg) 0:13 Into the hair | ![Strands become cables](stills/06-cables.jpg) 0:15 Strands become cables |
| ![The drop](stills/07-gills.jpg) 0:17 The drop | ![One mushroom](stills/08-mushroom.jpg) 0:17 One mushroom | ![An endless farm](stills/09-farm.jpg) 0:21 An endless farm |
| ![Frost takes it](stills/10-ice.jpg) 0:23 Frost takes it | ![A frozen planet](stills/11-planet.jpg) 0:26 A frozen planet | ![A galaxy of strands](stills/12-galaxy.jpg) 0:29 A galaxy of strands |

The last star turns the same orange as the street lamps and flickers like the one in the first shot.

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
- Frames 390–399 and 716–719 are missing on purpose. They are black in the film.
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

## What is still weak

- Her half turn at 0:05 reads more as a pause than a scare.
- Her left sleeve tapers to a point in a few frames, with no clear hand.
- Her hair bunches up for about three frames mid-run, at 0:11.8.
- At 0:14.8 you can see one set of strands fade as another comes in.

## Licence

[MIT](LICENSE)
