// Google Analytics, loaded only on the public site and not in embedded views.
if (location.hostname.endsWith('dubinspaths.com') && !location.search.includes('embed')) {
  window.dataLayer = window.dataLayer || [];
  window.gtag = function () { window.dataLayer.push(arguments); };
  window.gtag('js', new Date());
  window.gtag('config', 'G-VVLN8SV15F');
  const tag = document.createElement('script');
  tag.async = true;
  tag.src = 'https://www.googletagmanager.com/gtag/js?id=G-VVLN8SV15F';
  document.head.appendChild(tag);
}
