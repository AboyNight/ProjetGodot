extends Node3D

const CHARACTER_SCRIPT := preload("res://AdvancedPhysicalLocomotion/Character/physical_character_controller.gd")

var player: Node3D
var camera: Camera3D
var debug_label: Label


func _ready() -> void:
	_setup_environment()
	_setup_course()
	player = CHARACTER_SCRIPT.new()
	player.name = "APLPlayer"
	player.position = Vector3(0.0, 0.02, 8.0)
	add_child(player)

	camera = Camera3D.new()
	camera.name = "OrbitCamera"
	camera.position = Vector3(5.5, 4.0, 12.5)
	camera.current = true
	add_child(camera)

	debug_label = Label.new()
	debug_label.position = Vector2(18.0, 18.0)
	debug_label.size = Vector2(520.0, 160.0)
	add_child(debug_label)

	print("[APL Lab] ZQSD move, Shift sprint, Ctrl crouch, Space jump, R recovery")


func _process(delta: float) -> void:
	if player == null:
		return
	var target: Vector3 = player.global_position + Vector3(0.0, 1.0, 0.0)
	var desired_camera: Vector3 = target + Vector3(5.5, 3.2, 7.5)
	camera.global_position = camera.global_position.lerp(desired_camera, 1.0 - exp(-delta * 5.0))
	camera.look_at(target, Vector3.UP)

	var data: Dictionary = player.call("get_debug_dictionary")
	debug_label.text = (
		"APL PHYSICAL LOCOMOTION\n"
		+ "State: %s\nReference: %s\nSpeed: %.2f m/s\n"
		+ "COM: (%.2f, %.2f, %.2f)\nFallen: %s  Ragdoll: %s\n"
		+ "Balance margin: %.3f m\nCorrective steps: %d  Stepping: %s\n"
		+ "Grips: L=%s  R=%s"
	) % [
		data["state"], data["reference"], data["speed"],
		data["com"].x, data["com"].y, data["com"].z,
		str(data["fallen"]), str(data["ragdoll"]),
		float(data["balance_margin"]), int(data["corrective_steps"]),
		str(data["stepping"]), str(data["grip_l"]), str(data["grip_r"])
	]


func _setup_environment() -> void:
	var world := WorldEnvironment.new()
	var environment := Environment.new()
	environment.background_mode = Environment.BG_SKY
	var sky := Sky.new()
	var sky_material := ProceduralSkyMaterial.new()
	sky_material.sky_top_color = Color(0.22, 0.38, 0.64)
	sky_material.sky_horizon_color = Color(0.76, 0.82, 0.88)
	sky.sky_material = sky_material
	environment.sky = sky
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	environment.ambient_light_energy = 0.8
	world.environment = environment
	add_child(world)

	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-52.0, -35.0, 0.0)
	sun.light_energy = 1.4
	sun.shadow_enabled = true
	add_child(sun)


func _setup_course() -> void:
	_add_box("Ground", Vector3(60.0, 1.0, 60.0), Vector3(0.0, -0.5, 0.0), Vector3.ZERO)
	_add_box("Ramp", Vector3(6.0, 0.35, 8.0), Vector3(0.0, 0.45, -10.0), Vector3(deg_to_rad(8.0), 0.0, 0.0))
	for i in 5:
		var height := float(i + 1) * 0.22
		_add_box("Stair_%d" % i, Vector3(3.0, height, 0.46),
			Vector3(8.0, height * 0.5, -8.0 - i * 0.46), Vector3.ZERO)
	_add_box("StairTop", Vector3(3.0, 1.1, 2.0), Vector3(8.0, 0.55, -11.8), Vector3.ZERO)
	_add_box("LowObstacle", Vector3(1.5, 0.25, 0.5), Vector3(-4.0, 0.125, -2.0), Vector3.ZERO)
	_add_box("Block", Vector3(1.8, 1.2, 1.8), Vector3(-4.0, 0.6, -12.0), Vector3.ZERO)
	_add_box("ClimbWall", Vector3(4.0, 3.0, 0.6), Vector3(0.0, 1.5, -18.0), Vector3.ZERO)
	_add_box("Ledge", Vector3(4.2, 0.16, 0.8), Vector3(0.0, 3.02, -18.0), Vector3.ZERO)
	_add_box("TopPlatform", Vector3(4.0, 0.25, 4.0), Vector3(0.0, 3.15, -20.8), Vector3.ZERO)
	_add_box("LowBeam", Vector3(4.0, 0.25, 0.35), Vector3(4.5, 1.05, 2.0), Vector3.ZERO)


func _add_box(name: String, size: Vector3, position: Vector3, rotation_value: Vector3) -> void:
	var body := StaticBody3D.new()
	body.name = name
	body.position = position
	body.rotation = rotation_value
	add_child(body)

	var collision := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	collision.shape = shape
	body.add_child(collision)

	var mesh_instance := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = size
	mesh_instance.mesh = mesh
	var material := StandardMaterial3D.new()
	material.albedo_color = Color(0.38, 0.41, 0.40) if name != "ClimbWall" else Color(0.42, 0.46, 0.52)
	material.roughness = 0.88
	mesh_instance.material_override = material
	body.add_child(mesh_instance)
