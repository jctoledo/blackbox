/* The course guide uses Lap 2. Raw traces and playback samples stay separate. */
export function drawDriveMap(svg, data) {
    const width = 720;
    const height = 288;
    const traces = data.laps.map(lap => lap.points.map(([, east, north]) => [east, north]));
    const { p1, p2 } = data.startLine;
    const coordinates = [...traces.flat(), p1, p2];
    const east = coordinates.map(point => point[0]);
    const north = coordinates.map(point => point[1]);
    const eastMin = Math.min(...east);
    const northMin = Math.min(...north);
    const eastSpan = Math.max(...east) - eastMin;
    const northSpan = Math.max(...north) - northMin;
    // North points right and west points up, at the same scale on both axes.
    const scale = Math.min((width - 72) / northSpan, (height - 48) / eastSpan);
    const left = (width - northSpan * scale) / 2;
    const top = (height - eastSpan * scale) / 2;
    const project = ([e, n]) => [left + (n - northMin) * scale, top + (e - eastMin) * scale];
    const path = points => points.map((point, index) =>
        (index ? 'L' : 'M') + project(point).map(axis => axis.toFixed(2)).join(' '),
    ).join(' ');

    // Average seven consecutive fixes for the guide stroke only. Lap 2's
    // endpoints are adjacent recorded timing crossings, so the window can wrap.
    const lap = traces[1];
    const guide = lap.map((_, index) => {
        let e = 0;
        let n = 0;
        for (let offset = -3; offset <= 3; offset++) {
            const point = lap[(index + offset + lap.length) % lap.length];
            e += point[0];
            n += point[1];
        }
        return [e / 7, n / 7];
    });
    svg.setAttribute('viewBox', `0 0 ${width} ${height}`);
    svg.querySelector('[data-course-guide]').setAttribute('d', path(guide) + 'Z');
    for (const [index, name] of ['one', 'two'].entries()) {
        const trace = svg.querySelector(`[data-lap-${name}]`);
        if (trace) trace.setAttribute('d', path(traces[index]));
    }

    const [x1, y1] = project(p1);
    const [x2, y2] = project(p2);
    const gate = svg.querySelector('[data-start]');
    if (gate) {
        for (const [attribute, value] of Object.entries({ x1, y1, x2, y2 })) gate.setAttribute(attribute, value);
    }
    const [x, y] = project(lap[0]);
    const halfTick = 4 * scale / Math.hypot(x2 - x1, y2 - y1);
    const dx = (x2 - x1) * halfTick;
    const dy = (y2 - y1) * halfTick;
    svg.querySelector('[data-finish-tick]').setAttribute('d', `M${x-dx} ${y-dy}L${x+dx} ${y+dy}`);
    const label = svg.querySelector('[data-start-label]');
    label.setAttribute('x', x + 16);
    // Keep the label below the non-scaling rail stroke at narrow widths.
    label.setAttribute('y', height - 23);

    const scaleX = 40;
    const scaleY = 267;
    const scaleEnd = scaleX + 25 * scale;
    svg.querySelector('[data-map-scale]').setAttribute('d', `M${scaleX} ${scaleY-4}v8m0 -4H${scaleEnd}m0 -4v8`);
    const scaleLabel = svg.querySelector('[data-map-scale-label]');
    scaleLabel.setAttribute('x', scaleX);
    scaleLabel.setAttribute('y', scaleY - 10);
    return project;
}
