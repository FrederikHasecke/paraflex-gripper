# Media shot list

Every image referenced by the root README already exists as a grey
**placeholder** with the same filename. To fill one in, overwrite the file
and keep the name and extension. No README edits are needed.

To list the placeholders that still need replacing:

```bash
grep -l paraflex-placeholder media/images/*
```

To list the text values still to fill in the README:

```bash
grep -n FILL README.md
```

## General guidelines

- **Background:** plain and uncluttered (a white or grey desk, or a matte mat). Keep the same setup across the use-case clips so they look like one series.
- **Lighting:** diffuse and bright, without hard shadows over the fins.
- **Framing:** for the use-case clips, keep the gripper and object filling the frame. For the hero shot, show the whole arm.
- **GIFs:** 6–10 s, 12–15 fps, ≤ 720 px wide, **≤ 8 MB** each (GitHub stops rendering large GIFs inline). Make them with [`tools/make-gif.sh`](../tools/make-gif.sh) from an MP4 clip.
- **Photos:** JPEG, ~1600 px on the long edge, ≤ 1 MB.
- **Renders and diagrams:** PNG, transparent or white background, ≤ 1 MB.
- **Source videos:** keep raw clips out of Git. Put full videos on YouTube; keep only short, trimmed clips in `videos/`. For an inline player in the README, drag the MP4 (≤ 10 MB) into the GitHub web editor and paste the resulting `github.com/user-attachments/assets/…` URL on its own line; a relative link to `media/videos/` only downloads.
- **Third-party media:** keep its attribution and license beside the file.

## Files to supply

### Headline

| File | Content | Format |
|---|---|---|
| `images/hero-demo.gif` | **The most important asset.** A short montage: the arm teleoperated, the jaws closing, and a few pickups. Use takes that are not in the use-case grid. | GIF, 600 px, 12–15 s |
| `images/social-preview.png` | Not used in the README. Upload it under **GitHub → Settings → Social preview**. Hero photo plus project name. | PNG, **1280 × 640** |

### Use cases (README grid, shown at 260 px)

Shoot them all from the same angle, background and distance. A square or 4:3 crop works best in the grid.

| File | Content | Suggested objects |
|---|---|---|
| `images/usecase-precision.gif` | Picking very small items with the fin tips | Screw, grain of rice, match |
| `images/usecase-fragile.gif` | Pick and place without damage | Egg, strawberry, tomato, chips |
| `images/usecase-irregular.gif` | Fins conforming to odd shapes | Apple, banana, toy figure, pine cone |
| `images/usecase-cylindrical.gif` | Centred grasp on round objects | AAA battery, lipstick (lifted standing); a larger cylinder to show the fins wrapping around it |
| `images/usecase-slippery.gif` | Smooth glass and ceramic lifted by the rim, one fin inside and one outside | Espresso cup, glass |
| `images/usecase-flat.gif` | Picking a thin, flat object off the table; parallel jaws help here | Credit card, phone, book |
| `images/usecase-deformable.gif` | Soft and deformable items | T-shirt corner, plastic bag, sponge |
| `images/usecase-stacking.gif` | Placing precisely: stacking, standing objects upright | Dice, lipstick (a different take from the cylindrical clip) |
| `images/usecase-policy.gif` | Autonomous rollout of a trained policy; add "policy" or "4× speed" to the caption | Whatever the policy was trained on |

Optional extras for later rows: a bimanual handover (XLeRobot or two arms), pouring, or opening a drawer.

### Mechanism and design

| File | Content | Format |
|---|---|---|
| `images/wrist-orientation.gif` | SO-101 leader and ParaFlex follower side by side during teleoperation, rolling the wrist into the upright pose (camera on top). Shows how the handling differs from the stock SO-101. | GIF, 720 px, 6–8 s |
| `images/mechanism.gif` | Jaws closing on an object (a servo box), showing the parallel travel and the fins bending around it. | GIF, 360–720 px |
| `images/fin-closeup.jpg` | Macro of one fin bending around an object (a ball or an egg) | JPEG |
| `images/render-dimensions.png` | Front and side views with the main dimensions: stroke, finger length, envelope | PNG |
| `images/render-exploded.png` | Exploded view with labelled parts: body, gear, jaws, finger carriers, fins, servo, screws | PNG |
| `images/render-section.png` | Section or cut-away of the drive train and fin ribs | PNG |

### Build

| File | Content | Format |
|---|---|---|
| `images/bom-flatlay.jpg` | Every printed part, the servo and the fasteners, laid out and labelled | JPEG |
| `images/print-orientation.png` | Slicer screenshot of the plate(s) with the parts in print orientation | PNG |
| `images/assembly-01.jpg` … `assembly-05.jpg` | One photo per assembly step. Add more by copying a row in the README table. | JPEG, 4:3 |
| `images/mount-so101.jpg` | The gripper mounted on the SO-101 wrist, showing the screws | JPEG |

### Videos (hosted, linked from the README)

| What | Where it goes in the README |
|---|---|
| Full demo, 1–2 min, with object captions | `FILL_VIDEO_ID` in the Demo section |
| Assembly video (optional) | "Assembly video" line in the Assembly section |
