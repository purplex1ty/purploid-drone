// settings-page: tune pid

document.addEventListener("DOMContentLoaded", () => {
    let pid_data = { msg: "set_pid_constants", roll: { p: "...", i: "...", d: "...", }, pitch: { p: "...", i: "...", d: "...", }, yaw: { p: "...", i: "...", d: "...", } }

    function update_inputs(get_set) {
        const axes = ["roll", "pitch", "yaw"];
        const terms = ["p", "i", "d"];
        const rows = document.querySelectorAll("#pid_tuning table tr");

        axes.forEach((axis, a) => {
            const inputs = rows[a + 1].querySelectorAll("input");
            terms.forEach((term, t) => {
                if (get_set) // write to inputs
                    inputs[t].valueAsNumber = pid_data[axis][term];
                else if (!isNaN(inputs[t].valueAsNumber))   // read from inputs
                    pid_data[axis][term] = inputs[t].valueAsNumber;
            });
        });
    };

    document.querySelector("#pid_tuning div button").onclick = () => {
        update_inputs(false);
        pid_data.msg = "set_pid_constants";
        pid_data.save_permanently = document.querySelector("#pid_tuning div input").checked;
        document.querySelector("#pid_tuning div input").checked = false;
        websocket.send(JSON.stringify(pid_data));
    }

    document.querySelector("#calibrate_sensors button").onclick = () => {
        websocket.send("{\"msg\": \"calibrate_sensors\"}");
    }

    websocket.onmessage = (e) => {
        let data;
        try { data = JSON.parse(e.data); } catch { return; }
        if (data.msg != "send_pid_constants")
            return;

        pid_data = data;
        update_inputs(true);
    }

    websocket.onopen = (e) => {
        console.log('WS connection opened');
        websocket_connected = true;
        websocket.send(JSON.stringify({ msg: "get_pid_constants" }));
    }
});