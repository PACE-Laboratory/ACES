(() => {
  const assets = new URL(".", document.currentScript.src);
  const favicon = document.querySelector('link[rel="icon"]');

  function updateLogo() {
    const dark = document.body.dataset.mdColorScheme === "slate";
    const url = new URL(dark ? "logo-dark.png" : "logo.png", assets);

    document.querySelectorAll('[data-md-component="logo"] img')
      .forEach(img => img.src = url.href);

    favicon.href = url.href;
  }

  new MutationObserver(updateLogo).observe(document.body, {
    attributeFilter: ["data-md-color-scheme"]
  });

  updateLogo();
})();