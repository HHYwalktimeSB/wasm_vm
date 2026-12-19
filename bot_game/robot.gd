extends CharacterBody3D

const TRACK_SPACING := 1.3
const WHEEL_RADIUS := 0.16
@export var debug_on_start := false
var backend: Dictionary
var motor_pipe: FileAccess

func _ready() -> void:
	var executable := "bot_motor_host.exe" if OS.has_feature("windows") else "bot_motor_host"
	var path := ProjectSettings.globalize_path("res://bin/" + executable)
	var guest := ProjectSettings.globalize_path("res://bin/drive.wasm")
	var args := PackedStringArray([guest])
	if debug_on_start:
		args.append("--debug")
	backend = OS.execute_with_pipe(path, args)
	if backend.is_empty():
		push_error("Cannot start motor host. Build bot_motor_host first.")
		return
	motor_pipe = backend["stdio"]

# Call from the main thread, where physics ticks also use this pipe.
func debug_request(command: String) -> Dictionary:
	if motor_pipe == null or "\n" in command or "\r" in command:
		return {"ok": false, "error": "invalid request or motor host unavailable"}
	motor_pipe.store_line("debug " + command)
	motor_pipe.flush()
	var response: Variant = JSON.parse_string(motor_pipe.get_line())
	if response is Dictionary:
		return response
	return {"ok": false, "error": "invalid debug response"}

func _physics_process(delta: float) -> void:
	var tracks := read_motor_speeds() * (TAU * WHEEL_RADIUS / 60.0)
	var yaw_rate := (tracks.y - tracks.x) / TRACK_SPACING
	var forward := Vector3.FORWARD.rotated(Vector3.UP, rotation.y + yaw_rate * delta * 0.5)
	rotate_y(yaw_rate * delta)
	var travel := forward * (tracks.x + tracks.y) * 0.5
	velocity.x = travel.x
	velocity.z = travel.z
	velocity.y += get_gravity().y * delta
	move_and_slide()

func read_motor_speeds() -> Vector2:
	if motor_pipe == null:
		return Vector2.ZERO
	var input := Input.get_vector("ui_left", "ui_right", "ui_up", "ui_down")
	var forward := -input.y
	var left := roundi(clampf(forward + input.x, -1.0, 1.0) * 1000.0)
	var right := roundi(clampf(forward - input.x, -1.0, 1.0) * 1000.0)
	motor_pipe.store_line("tick %d %d" % [left, right])
	motor_pipe.flush()
	var fields := motor_pipe.get_line().split(" ")
	if fields.size() == 2 and fields[0].is_valid_int() and fields[1].is_valid_int():
		return Vector2(clampi(int(fields[0]), -150, 150), clampi(int(fields[1]), -150, 150))
	push_error("Motor host stopped responding. Check that drive.wasm exists and runs.")
	stop_backend()
	return Vector2.ZERO

func stop_backend() -> void:
	if motor_pipe != null:
		motor_pipe.close()
		motor_pipe = null
	if backend.has("pid") and OS.is_process_running(backend["pid"]):
		OS.kill(backend["pid"])
	backend.clear()

func _exit_tree() -> void:
	stop_backend()

