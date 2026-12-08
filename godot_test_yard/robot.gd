extends CharacterBody3D

@export var speed: float = 3.0
@onready var spawn_position: Vector3 = position

func _physics_process(delta: float) -> void:
	if Input.is_physical_key_pressed(KEY_R):
		position = spawn_position
		velocity = Vector3.ZERO
		return

	var direction := Input.get_vector("ui_left", "ui_right", "ui_up", "ui_down")
	velocity.x = direction.x * speed
	velocity.z = direction.y * speed
	velocity.y += get_gravity().y * delta
	move_and_slide()

