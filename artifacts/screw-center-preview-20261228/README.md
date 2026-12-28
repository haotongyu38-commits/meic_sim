# WIP geometry preview: left/right centre lead-screw wheel pair

`center_screw_preview.mp4` (9.8 s, 1280x720, 10 fps): pure geometry preview, NOT stair acceptance.
Shows the red BR at stairs staging with `climb_left/right_link` (x=0, y=±0.17 m, r=0.10 m)
sliding q=0 → 0.55 m and back.  For visibility the preview raises the base proportionally
with q (`base_z=0.121+0.55*q`); this is a display trick only, not a physics result.

Current status: physical stair gait is NOT passing (centre wheel/step edge collision and
four-wheel cross-level landing not achieved). Commit af868a2 / docs/REWORK.md.
