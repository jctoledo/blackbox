/* Positions come from the public replay's relative-coordinate recording. */
(() => {
    const section = document.getElementById('real-drive');
    const spread = section.querySelector('.lap-preview-spread');
    const figure = section.querySelector('.lap-preview');
    const slider = figure.querySelector('input');
    const clock = figure.querySelector('output');
    const follow = figure.querySelector('button');
    const finish = [...figure.querySelectorAll('[data-lap-finish]')];
    const markers = [figure.querySelector('.lap-preview-one'), figure.querySelector('.lap-preview-two')];
    const layout = matchMedia('(min-width: 900px) and (min-height: 700px) and (prefers-reduced-motion: no-preference)');
    let laps;
    let project;
    let duration;
    let manual = false;
    let frame = 0;
    let shown;

    function format(seconds) {
        const ticks = Math.round(seconds * 10);
        return Math.floor(ticks / 600) + ':' + ((ticks % 600) / 10).toFixed(1).padStart(4, '0');
    }

    function position(lap, elapsed) {
        const points = lap.points;
        const time = Math.min(elapsed, lap.duration);
        let low = 0;
        let high = points.length - 1;
        while (high - low > 1) {
            const middle = Math.floor((low + high) / 2);
            if (points[middle][0] <= time) low = middle;
            else high = middle;
        }
        const [t0, x0, y0] = points[low];
        const [t1, x1, y1] = points[high];
        const part = t1 > t0 ? Math.max(0, Math.min(1, (time - t0) / (t1 - t0))) : 0;
        return project([x0 + (x1 - x0) * part, y0 + (y1 - y0) * part]);
    }

    function render(seconds) {
        const elapsed = Math.max(0, Math.min(duration, seconds));
        // Sub-frame changes are useful only when the recorded position changes visibly.
        const tick = Math.round(elapsed * 30);
        if (tick === shown) return;
        shown = tick;
        clock.textContent = format(elapsed);
        slider.value = elapsed === duration ? slider.max : elapsed;
        slider.setAttribute('aria-valuetext', clock.textContent);
        laps.forEach((lap, index) => {
            const [x, y] = position(lap, elapsed);
            markers[index].setAttribute('transform', `translate(${x} ${y})`);
            finish[index].hidden = elapsed < lap.duration;
        });
    }

    function update() {
        frame = 0;
        if (!layout.matches || manual || !section.classList.contains('lap-scroll-active')) return;
        const rect = section.getBoundingClientRect();
        if (rect.bottom < 0 || rect.top > innerHeight) return;
        const sectionStyle = getComputedStyle(section);
        const top = parseFloat(getComputedStyle(spread).top);
        const paddingStart = parseFloat(sectionStyle.paddingBlockStart);
        const travel = rect.height - spread.offsetHeight - paddingStart - parseFloat(sectionStyle.paddingBlockEnd);
        if (travel > 0) render(duration * (top - rect.top - paddingStart) / travel);
    }

    function queue() {
        if (!frame) frame = requestAnimationFrame(update);
    }

    function syncLayout() {
        const active = layout.matches && !document.documentElement.classList.contains('site-motion-paused');
        section.classList.toggle('lap-scroll-active', active);
        follow.hidden = !active || !manual;
        queue();
    }

    function prepare(data) {
        laps = data.laps;
        duration = Math.max(...laps.map(lap => lap.duration));
        // Preserve the replay's orientation and equal metre scale.
        const coordinates = [...data.centerline, ...laps.flatMap(lap => lap.points.map(([, x, y]) => [x, y]))];
        const xs = coordinates.map(([, y]) => y);
        const ys = coordinates.map(([x]) => -x);
        const left = Math.min(...xs);
        const bottom = Math.min(...ys);
        const width = Math.max(...xs) - left;
        const height = Math.max(...ys) - bottom;
        const scale = Math.min(390 / width, 195 / height);
        project = ([x, y]) => [
            (440 - width * scale) / 2 + (y - left) * scale,
            (245 - height * scale) / 2 + (height + x + bottom) * scale,
        ].map(value => Math.round(value * 10) / 10);

        const path = data.centerline.map((point, index) => (index ? 'L' : 'M') + project(point).join(' '));
        figure.querySelector('.lap-preview-route').setAttribute('d', path.join(' ') + 'Z');
        const line = figure.querySelector('.lap-preview-start');
        const [x1, y1] = project(data.startLine.p1);
        const [x2, y2] = project(data.startLine.p2);
        for (const [attribute, value] of Object.entries({ x1, y1, x2, y2 })) line.setAttribute(attribute, value);
        slider.max = Math.ceil(duration * 10) / 10;
        figure.hidden = false;
        render(0);
        syncLayout();
        addEventListener('scroll', queue, { passive: true });
        addEventListener('resize', queue);
        layout.addEventListener('change', syncLayout);
        new MutationObserver(syncLayout).observe(document.documentElement, { attributes: true, attributeFilter: ['class'] });
        slider.addEventListener('input', () => {
            manual = true;
            render(Number(slider.value));
            follow.hidden = !section.classList.contains('lap-scroll-active');
        });
        follow.addEventListener('click', () => {
            manual = false;
            follow.hidden = true;
            slider.focus({ preventScroll: true });
            queue();
        });
    }

    async function load() {
        try {
            const response = await fetch(section.querySelector('a').href);
            if (!response.ok) return;
            const replay = new DOMParser().parseFromString(await response.text(), 'text/html');
            const data = replay.querySelector('script[data-drive-data]');
            if (data) prepare(JSON.parse(data.textContent));
        } catch {
            // The original replay link and lap times remain usable when the preview is unavailable.
        }
    }

    if ('IntersectionObserver' in window) {
        const observer = new IntersectionObserver(entries => {
            if (!entries.some(entry => entry.isIntersecting)) return;
            observer.disconnect();
            load();
        }, { rootMargin: '420px 0px' });
        observer.observe(section);
    } else load();
})();
