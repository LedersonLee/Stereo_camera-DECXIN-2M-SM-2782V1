# Repository Layout Notes

## Goal

Keep this workspace easy to publish as a Git repository by separating
version-controlled source files from local-only runtime artifacts.

## Conventions

- Add ROS 2 packages under `src/`.
- Keep package-specific launch and config files inside each package.
- Keep large datasets under `data/`, but do not commit the image files.
- Keep generated screenshots and validation outputs under `stereo_snapshots/`,
  but do not commit the image files.
- Do not commit `build/`, `install/`, or `log/`.

## Recommended Next Steps

- Initialize a Git repository at the workspace root.
- Add a remote once the hosting repository is ready.
- Commit source and documentation first, then selectively add any small sample
  assets only if they are genuinely needed for reproduction.

