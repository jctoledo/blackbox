/* Positions come from the public replay's relative-coordinate recording. */
(() => {
    const section = document.getElementById('real-drive');
    const figure = section.querySelector('.lap-preview');
    const slider = figure.querySelector('input');
    const clock = figure.querySelector('output');
    const finishButton = figure.querySelector('.lap-preview-finish');
    const finish = [...figure.querySelectorAll('[data-lap-finish]')];
    const markers = [figure.querySelector('.lap-preview-one'), figure.querySelector('.lap-preview-two')];
    let laps;
    let project;
    let duration;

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
        clock.textContent = format(elapsed);
        const finishedLaps = [];
        laps.forEach((lap, index) => {
            const [x, y] = position(lap, elapsed);
            markers[index].setAttribute('transform', `translate(${x} ${y})`);
            const finished = elapsed >= lap.duration;
            finish[index].textContent = finished ? 'Finished' : 'On course';
            if (finished) finishedLaps.push(lap.name);
        });
        const finishSummary = finishedLaps.length === 2 ? ', both laps finished' :
            finishedLaps.length === 1 ? `, ${finishedLaps[0]} finished` : '';
        const minutes = Math.floor(elapsed / 60);
        const secondsIntoMinute = (elapsed % 60).toFixed(1);
        const elapsedLabel = minutes ? `${minutes} minute, ${secondsIntoMinute} seconds` : `${secondsIntoMinute} seconds`;
        slider.setAttribute('aria-valuetext', elapsedLabel + finishSummary);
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
        slider.max = duration;
        function showLapTwoFinish() {
            slider.value = laps[1].duration;
            render(laps[1].duration);
        }
        slider.addEventListener('input', () => render(Number(slider.value)));
        finishButton.addEventListener('click', showLapTwoFinish);
        showLapTwoFinish();
        figure.hidden = false;
    }

    async function load() {
        try {
            const response = await fetch(section.querySelector('[data-full-replay]').href);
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
