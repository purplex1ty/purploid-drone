// monitor-page: update displayed data

document.addEventListener("DOMContentLoaded", () => {
    let bmp180 = { p: "...", a: "...", t: "..." };
    let mpu6050 = { g: { r: "...", p: "...", y: "..." }, a: { x: "...", y: "...", z: "..." }, t: "..." };
    let drone = { o: { r: "...", p: "...", y: "..." } };
    let elements = ["monitor-bmp180-pressure", "monitor-bmp180-altitude", "monitor-bmp180-temperature", "monitor-mpu6050-gyroscope", "monitor-mpu6050-accelerometer", "monitor-mpu6050-temperature", "monitor-drone-orientation"];
    for (let i = 0; i < elements.length; i++) {
        elements[i] = document.getElementById(elements[i]);
    }

    websocket.onmessage = (e) => {
        let data;
        try { data = JSON.parse(e.data); } catch { return; }
        if (data.msg !== "update_monitor")
            return;

        if (data.bmp180) bmp180 = data.bmp180;
        if (data.mpu6050) mpu6050 = data.mpu6050;
        if (data.drone) drone = data.drone;

        elements[0].textContent = Number.parseFloat(bmp180.p).toFixed(0) + " hPa";
        elements[1].textContent = Number.parseFloat(bmp180.a).toFixed(0) + " m";
        elements[2].textContent = Number.parseFloat(bmp180.t).toFixed(1) + " °C";
        elements[3].textContent = `roll: ${Number.parseFloat(mpu6050.g.r).toFixed(1)}, pitch: ${Number.parseFloat(mpu6050.g.p).toFixed(1)}, yaw: ${Number.parseFloat(mpu6050.g.y).toFixed(1)}`;
        elements[4].textContent = `x: ${Number.parseFloat(mpu6050.a.x).toFixed(1)}, y: ${Number.parseFloat(mpu6050.a.x).toFixed(1)}, z: ${Number.parseFloat(mpu6050.a.x).toFixed(1)}`;
        elements[5].textContent = Number.parseFloat(mpu6050.t).toFixed(1) + " °C";
        elements[6].textContent = `roll: ${Number.parseFloat(drone.o.r).toFixed(1)}, pitch: ${Number.parseFloat(drone.o.p).toFixed(1)}, yaw: ${Number.parseFloat(drone.o.y).toFixed(1)}`;;
    }
});