// control-page: instantiate joysticks and sliders and transmit data

class Joystick {
    constructor(joystick_element) {
        this.joystick_element = joystick_element;
        this.joystick_element.style.cssText += "position:absolute;display:block;border-radius:50%;cursor:pointer;user-select:none;touch-action:none;";
        this.joystick_element.classList.add("prevent-select");
        this.handle = document.createElement("handle");
        this.joystick_element.appendChild(this.handle);
        this.handle.style.cssText = "position:absolute;display:block;border-radius:50%;transform:translate(-50%,-50%);user-select:none;pointer-events:none;touch-action:none;";
        this.handle.classList.add("prevent-select");
        this.x = this.y = 0.0;
        this.pointer = null;

        this.joystick_element.addEventListener("pointerdown", (e) => {
            if (this.pointer !== null) return;
            this.pointer = e.pointerId;
            this.joystick_element.setPointerCapture(e.pointerId);
            this.on_move(e);
        });
        this.joystick_element.addEventListener("pointermove", (e) => this.on_move(e));
        this.joystick_element.addEventListener("pointerup", (e) => this.on_up(e));
        this.joystick_element.addEventListener("pointercancel", (e) => this.on_up(e));
        this.set_handle_position();
    }

    set_handle_position() {
        this.pos_changed = true;
        this.handle.style.left = this.x * 50 + 50 + "%";
        this.handle.style.top = this.y * 50 + 50 + "%";
    }

    on_move(e) {
        if (this.pointer !== e.pointerId) return;
        const rect = this.joystick_element.getBoundingClientRect();
        const radius = rect.width / 2.0;
        this.x = (e.clientX - (rect.left + radius)) / radius;
        this.y = (e.clientY - (rect.top + radius)) / radius;
        if (Math.abs(this.x) < .2)
            this.x = 0.0;
        if (Math.abs(this.y) < .2)
            this.y = 0.0;
        const dist = Math.hypot(this.x, this.y);
        if (dist > 1.0) {
            this.x /= dist;
            this.y /= dist;
        }
        this.set_handle_position();
    }

    on_up(e) {
        if (this.pointer !== e.pointerId) return;
        this.pointer = null;
        const anim = () => {
            this.x = this.x * .8;
            this.y = this.y * .8;
            if (Math.abs(this.x) < .01)
                this.x = 0.0;
            if (Math.abs(this.y) < .01)
                this.y = 0.0;
            this.set_handle_position();
            if ((Math.abs(this.x) + Math.abs(this.y)) > 0 && this.pointer == null) requestAnimationFrame(anim);
        }
        requestAnimationFrame(anim);
    }
}

class Slider {
    constructor(slider_element) {
        this.slider_element = slider_element;
        this.slider_element.style.cssText += "position:absolute;display:block;cursor:pointer;user-select:none;touch-action:none;";
        this.slider_element.classList.add("prevent-select");
        this.handle = document.createElement("handle");
        this.slider_element.appendChild(this.handle);
        this.handle.style.cssText = "position:absolute;display:block;transform:translate(-50%,-50%);top:50%;user-select:none;pointer-events:none;touch-action:none;";
        this.handle.classList.add("prevent-select");
        this.value = 0.0;
        this.pointer = null;

        this.slider_element.addEventListener("pointerdown", (e) => {
            if (this.pointer !== null) return;
            this.pointer = e.pointerId;
            this.slider_element.setPointerCapture(e.pointerId);
            this.on_move(e);
        });
        this.slider_element.addEventListener("pointermove", (e) => this.on_move(e));
        this.slider_element.addEventListener("pointerup", (e) => this.on_up(e));
        this.slider_element.addEventListener("pointercancel", (e) => this.on_up(e));
        this.set_handle_position();
    }

    set_handle_position() {
        this.pos_changed = true;
        this.handle.style.left = this.value * 100.0 + "%";
    }

    on_move(e) {
        if (this.pointer !== e.pointerId) return;
        const rect = this.slider_element.getBoundingClientRect();
        this.value = (e.clientX - rect.left) / rect.width;
        if (this.value < .05) this.value = 0.0;
        if (this.value > .95) this.value = 1.0;
        this.set_handle_position();
    }

    on_up(e) {
        if (this.pointer !== e.pointerId) return;
        this.pointer = null;
    }
}

function setup_control_page() {
    const params = new URLSearchParams(window.location.search);
    let active_mode = params.get("mode");
    if (!params.has("mode"))
        active_mode = 0;

    document.querySelectorAll("#control_mode_select a")[active_mode].id = "active_mode";
    if (active_mode == 0) {
        document.getElementById("attitude_control").classList.add("active_mode");

        const joysticks = [];
        for (const joystick of document.getElementsByTagName("joystick")) {
            joysticks.push(new Joystick(joystick));
        }

        setInterval(() => {
            const pitch_roll = joysticks.find((joystick) => { if (joystick.joystick_element.id == "pitch_roll") return true; });
            const throttle_yaw = joysticks.find((joystick) => { if (joystick.joystick_element.id == "throttle_yaw") return true; });

            // send all joystick control data merged via websocket
            if (websocket_connected && (pitch_roll.pos_changed || throttle_yaw.x != 0 || throttle_yaw.y != 0)) {
                pitch_roll.pos_changed = throttle_yaw.pos_changed = false;
                websocket.send(JSON.stringify({ msg: "set_attitude_target", "r": pitch_roll.x, "p": -pitch_roll.y, "y": throttle_yaw.x, "t": -throttle_yaw.y }));
            }
        }, 100);
    } else {
        document.getElementById("separate_motor_control").classList.add("active_mode");

        const sliders = [];
        for (const slider of document.getElementsByTagName("slider")) {
            sliders.push(new Slider(slider));
        }
        const slider_ids = sliders.map((slider) => slider.slider_element.id);

        setInterval(() => {
            // send all slider control data merged via websocket
            if (websocket_connected && sliders.some((slider) => slider.pos_changed)) {
                let json_data = { msg: "set_motor_speeds" };
                sliders.forEach((slider, index) => { slider.pos_changed = false; json_data[index] = slider.value; });
                websocket.send(JSON.stringify(json_data));
            }
        }, 100);
    }
}

document.addEventListener("DOMContentLoaded", setup_control_page);

// on old page, when view transition is started
window.addEventListener('pageswap', (event) => {
    if (!event.activation)
        return;
    old_p = new URL(event.activation.entry.url).pathname;
    new_p = window.location.pathname;
    if (old_p == new_p) { // same control page, different query
        document.querySelector("main").classList.remove("view_transition");
        document.querySelector("#control_mode_select #active_mode").classList.add("view_transition");
    }
    else {
        document.querySelector("main").classList.add("view_transition");
        document.querySelector("#control_mode_select #active_mode").classList.remove("view_transition");
    }
});

// on new page, when first visible in transition
window.addEventListener('pagereveal', (event) => {
    if (!event.viewTransition)
        return;
    old_p = new URL(navigation.activation.from.url).pathname;
    new_p = window.location.pathname;
    if (old_p == new_p) { // same control page, different query
        document.querySelector("main").classList.remove("view_transition");
        document.querySelector("#control_mode_select #active_mode").classList.add("view_transition");
    }
    else {
        document.querySelector("main").classList.add("view_transition");
        document.querySelector("#control_mode_select #active_mode").classList.remove("view_transition");
    }
});