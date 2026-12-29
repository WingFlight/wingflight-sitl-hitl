// The panels over the field: one is open at a time, Escape and its cross close it.
const $ = (id) => document.getElementById(id);

export class Panels {
  // panels: { button id: { panel, onOpen, onClose } }
  constructor(panels) {
    this.panels = panels;
    this.current = null;
    for (const [id, { panel }] of Object.entries(panels)) {
      $(panel).querySelector(".close").addEventListener("click", () => this.toggle(id));
    }
    window.addEventListener("keydown", (event) => {
      if (event.key === "Escape" && this.current) this.toggle(this.current);
    });
  }

  toggle(id) {
    const before = this.current;
    if (before) this.set(before, false);
    if (id !== before) this.set(id, true);
  }

  set(id, open) {
    const { panel, onOpen, onClose } = this.panels[id];
    this.current = open ? id : null;
    $(panel).hidden = !open;
    $(id).setAttribute("aria-expanded", String(open));
    if (open) onOpen?.();
    else onClose?.();
  }
}

// A view from above for the card.
const SVG = "http://www.w3.org/2000/svg";

function outline(id) {
  const svg = document.createElementNS(SVG, "svg");
  const use = document.createElementNS(SVG, "use");
  use.setAttribute("href", `#outline-${id}`);
  svg.setAttribute("class", "outline");
  svg.setAttribute("aria-hidden", "true");
  svg.setAttribute("viewBox", "0 0 150 110");
  svg.append(use);
  return svg;
}

// The aircraft to choose from, the flown one marked.
export function showAircraft({ choices, aircraft }, onSelect) {
  const line = (className, textContent) => Object.assign(document.createElement("span"), { className, textContent });
  $("aircraft-list").replaceChildren(...choices.map(({ id, name, size, about }) => {
    const button = document.createElement("button");
    button.append(outline(id), line("size", name), line("name", size), line("about", about));
    button.setAttribute("aria-pressed", String(id === aircraft));
    button.addEventListener("click", () => onSelect(id));
    return button;
  }));
}

export function showBench({ configurator, name }) {
  $("address").textContent = configurator.address;
  $("bench-aircraft").textContent = `the ${name}`;
  $("configurator").href = configurator.url;
}
