@tool
class_name GooMesh
extends PrimitiveMesh
## UltraHandFx's default glue body: a main column and `strands` thin strings, each an open 1 m cylinder
## along Y (1 m wide), numbered in UV2.x (0 = the column). ultra_hand_glue.gdshader shapes, places and sags
## them; with another material they are just overlapping tubes.

@export_range(0, 6) var strands := 2:
	set(v):
		strands = v
		request_update()
@export_range(6, 64) var radial_segments := 20:
	set(v):
		radial_segments = v
		request_update()
@export_range(2, 64) var rings := 24: ## the shader bends it along its length
	set(v):
		rings = v
		request_update()


func _create_mesh_array() -> Array:
	var c := CylinderMesh.new()
	c.top_radius = 0.5
	c.bottom_radius = 0.5
	c.height = 1.0
	c.radial_segments = radial_segments
	c.rings = rings
	c.cap_top = false # open ends: the shader closes them in round dollops inside the parts
	c.cap_bottom = false
	var a := c.get_mesh_arrays()
	var n: int = a[Mesh.ARRAY_VERTEX].size()
	var verts := PackedVector3Array()
	var normals := PackedVector3Array()
	var uvs := PackedVector2Array()
	var uv2 := PackedVector2Array()
	var idx := PackedInt32Array()
	for s in strands + 1:
		var base := verts.size()
		verts.append_array(a[Mesh.ARRAY_VERTEX])
		normals.append_array(a[Mesh.ARRAY_NORMAL])
		uvs.append_array(a[Mesh.ARRAY_TEX_UV])
		for i in n:
			uv2.append(Vector2(s, 0.0))
		for i: int in a[Mesh.ARRAY_INDEX]:
			idx.append(base + i)
	var out := []
	out.resize(Mesh.ARRAY_MAX)
	out[Mesh.ARRAY_VERTEX] = verts
	out[Mesh.ARRAY_NORMAL] = normals
	out[Mesh.ARRAY_TEX_UV] = uvs
	out[Mesh.ARRAY_TEX_UV2] = uv2
	out[Mesh.ARRAY_INDEX] = idx
	return out
