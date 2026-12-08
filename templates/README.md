# Bridge Templates Folder

Drop any exported bridge project `.json` file into this folder to make it appear in the **Templates…** dropdown on the website.

- **Default startup template**: Put `(default)` anywhere in the filename (e.g. `My Optimized Bridge (default).json`) to load that bridge automatically when the app opens.
- **Removing templates**: Simply delete any `.json` file from this folder — it will automatically disappear from the dropdown.
- **Automatic GitHub Pages sync**: Every push to `main` automatically runs `node scripts/update-templates.js` in GitHub Actions to rebuild `manifest.json` and `manifest.js`.
- **Local `file://` usage**: If you add/remove files locally and double-click `index.html` without pushing, run `node scripts/update-templates.js` once to refresh the local catalog.
