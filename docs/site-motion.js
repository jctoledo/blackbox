/* Decorative licensed footage; no remote media requests, sound, or timing claims. */
(()=>{
 const button=document.getElementById('motion-toggle'),hero=document.querySelector('.hero'),video=document.getElementById('hero-video');
 if(!button||!hero||!video)return;
 const reduced=matchMedia('(prefers-reduced-motion: reduce)'),connection=navigator.connection;
 let paused=false,visible=!('IntersectionObserver' in window),failed=false;
 const update=()=>{
  const staticPreference=reduced.matches||!!connection?.saveData;
  const still=paused||staticPreference;
  document.documentElement.classList.toggle('site-motion-paused',still);
  button.hidden=staticPreference;
  button.setAttribute('aria-pressed',String(paused));button.textContent=paused?'Resume page motion':'Pause page motion';
  if(still||document.hidden||!visible||failed){video.pause();return}
  if(!video.getAttribute('src'))video.src=video.dataset.src;
  video.muted=true;
  video.play()?.catch(()=>{}); // The poster remains behind the video when playback is blocked.
 };
 button.addEventListener('click',()=>{paused=!paused;update()});
 video.addEventListener('error',()=>{failed=true;video.hidden=true;update()});
 document.addEventListener('visibilitychange',update);
 reduced.addEventListener('change',update);connection?.addEventListener?.('change',update);
 if('IntersectionObserver' in window)new IntersectionObserver(entries=>{visible=entries[0].isIntersecting;update()}).observe(hero);
 update();
})();
