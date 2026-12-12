// Resolve the theme before first paint. Respect the docs' preference on a
// shared origin, but keep demo overrides separate from Furo's settings.
(() => {
  const system = matchMedia('(prefers-color-scheme: dark)');
  const root = document.documentElement;
  let preference;
  try {
    preference = localStorage.getItem('vegam-demo-theme') || localStorage.getItem('theme');
  } catch { /* Storage may be disabled. */ }

  function apply() {
    const dark = preference === 'dark' || (preference !== 'light' && system.matches);
    root.dataset.theme = dark ? 'dark' : 'light';
    const button = document.getElementById('theme');
    if (button) {
      button.title = dark ? 'Switch to light theme' : 'Switch to dark theme';
      button.setAttribute('aria-label', button.title);
    }
    window.dispatchEvent(new Event('themechange'));
  }

  apply();
  system.addEventListener('change', apply);
  document.addEventListener('DOMContentLoaded', () => {
    const button = document.getElementById('theme');
    if (!button) return;
    apply();
    button.onclick = () => {
      preference = root.dataset.theme === 'light' ? 'dark' : 'light';
      try { localStorage.setItem('vegam-demo-theme', preference); } catch { /* Session only. */ }
      apply();
    };
  });
})();
