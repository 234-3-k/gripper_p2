"""PBR 材质与透视壳体着色器构建及材质完整性审计。"""
import bpy


def _ensure_clean_tree(mat):
    """兼容 Blender 4.x 与 5.x 地初始化并清空材质节点树。"""
    if hasattr(mat, "use_nodes") and not mat.use_nodes:
        mat.use_nodes = True
    tree = mat.node_tree
    tree.nodes.clear()
    return tree


def _set_input(node, name, value):
    """仅当插槽存在时赋值，避免版本间小差异报错。"""
    sock = node.inputs.get(name)
    if sock is not None:
        sock.default_value = value


def _rgba(rgb):
    return (float(rgb[0]), float(rgb[1]), float(rgb[2]), 1.0)


def _populate_pbr_branch(nodes, links, spec, offset_y=0):
    """在指定节点树中构建不依赖 UV 的工业金属/橡胶 PBR 分支，返回 Principled BSDF 节点。"""
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (260, offset_y)
    _set_input(bsdf, "Base Color", _rgba(spec["base_color"]))
    _set_input(bsdf, "Metallic", float(spec["metallic"]))
    _set_input(bsdf, "Roughness", float(spec["roughness"]))
    _set_input(bsdf, "Specular IOR Level", float(spec.get("specular_ior_level", 0.5)))
    _set_input(bsdf, "Anisotropic", float(spec.get("anisotropic", 0.0)))

    # 使用物体空间坐标驱动微细喷砂/拉丝噪声，避免 STL 无 UV 时出现拉伸或报错
    tex_coord = nodes.new("ShaderNodeTexCoord")
    tex_coord.location = (-780, offset_y - 160)

    mapping = nodes.new("ShaderNodeMapping")
    mapping.location = (-580, offset_y - 160)
    vec_scale = spec.get("noise_vector_scale", [1.0, 1.0, 1.0])
    mapping.inputs["Scale"].default_value = (
        float(vec_scale[0]),
        float(vec_scale[1]),
        float(vec_scale[2]),
    )
    links.new(tex_coord.outputs["Object"], mapping.inputs["Vector"])

    noise = nodes.new("ShaderNodeTexNoise")
    noise.location = (-360, offset_y - 160)
    noise.inputs["Scale"].default_value = float(spec.get("noise_scale", 1800.0))
    noise.inputs["Detail"].default_value = float(spec.get("noise_detail", 5.0))
    noise.inputs["Roughness"].default_value = 0.6
    links.new(mapping.outputs["Vector"], noise.inputs["Vector"])

    bump = nodes.new("ShaderNodeBump")
    bump.location = (-120, offset_y - 180)
    bump.inputs["Strength"].default_value = float(spec.get("bump_strength", 0.02))
    bump.inputs["Distance"].default_value = float(spec.get("bump_distance", 0.0001))
    links.new(noise.outputs["Fac"], bump.inputs["Height"])

    bevel_radius = float(spec.get("bevel_radius_m", 0.0))
    if bevel_radius > 0.0:
        bevel = nodes.new("ShaderNodeBevel")
        bevel.location = (-360, offset_y - 380)
        bevel.samples = int(spec.get("bevel_samples", 4))
        bevel.inputs["Radius"].default_value = bevel_radius
        links.new(bevel.outputs["Normal"], bump.inputs["Normal"])

    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return bsdf


def _populate_ghost_branch(nodes, links, spec, offset_y=0):
    """在指定节点树中构建阴影全透明、边缘轮廓清晰的半透明壳体分支，返回末端 MixShader。"""
    transparent = nodes.new("ShaderNodeBsdfTransparent")
    transparent.location = (100, offset_y + 140)
    transparent.inputs["Color"].default_value = _rgba(spec["transparent_color"])

    shadow_transparent = nodes.new("ShaderNodeBsdfTransparent")
    shadow_transparent.location = (340, offset_y - 160)
    shadow_transparent.inputs["Color"].default_value = (1.0, 1.0, 1.0, 1.0)

    shell_bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    shell_bsdf.location = (100, offset_y - 120)
    _set_input(shell_bsdf, "Base Color", _rgba(spec["shell_color"]))
    _set_input(shell_bsdf, "Metallic", 0.0)
    _set_input(shell_bsdf, "Roughness", float(spec.get("shell_roughness", 0.08)))
    _set_input(shell_bsdf, "Specular IOR Level", 0.65)
    _set_input(shell_bsdf, "Coat Weight", float(spec.get("shell_coat_weight", 0.6)))
    _set_input(shell_bsdf, "Coat Roughness", float(spec.get("shell_coat_roughness", 0.05)))

    layer_weight = nodes.new("ShaderNodeLayerWeight")
    layer_weight.location = (-440, offset_y + 260)
    layer_weight.inputs["Blend"].default_value = float(spec.get("fresnel_blend", 0.22))

    mul = nodes.new("ShaderNodeMath")
    mul.location = (-220, offset_y + 260)
    mul.operation = "MULTIPLY"
    mul.inputs[1].default_value = float(spec.get("edge_opacity_boost", 0.55))
    links.new(layer_weight.outputs["Fresnel"], mul.inputs[0])

    add = nodes.new("ShaderNodeMath")
    add.location = (-40, offset_y + 260)
    add.operation = "ADD"
    add.use_clamp = True
    add.inputs[1].default_value = float(spec.get("base_opacity", 0.16))
    links.new(mul.outputs["Value"], add.inputs[0])

    mix_camera = nodes.new("ShaderNodeMixShader")
    mix_camera.location = (360, offset_y + 80)
    links.new(add.outputs["Value"], mix_camera.inputs["Fac"])
    links.new(transparent.outputs["BSDF"], mix_camera.inputs[1])
    links.new(shell_bsdf.outputs["BSDF"], mix_camera.inputs[2])

    light_path = nodes.new("ShaderNodeLightPath")
    light_path.location = (340, offset_y + 300)

    mix_shadow = nodes.new("ShaderNodeMixShader")
    mix_shadow.location = (560, offset_y)
    links.new(light_path.outputs["Is Shadow Ray"], mix_shadow.inputs["Fac"])
    links.new(mix_camera.outputs["Shader"], mix_shadow.inputs[1])
    links.new(shadow_transparent.outputs["BSDF"], mix_shadow.inputs[2])
    return mix_shadow


def build_pbr_material(name, spec):
    """按参数化规格创建不依赖 UV 的工业金属/橡胶 PBR 材质。"""
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name=name)
    tree = _ensure_clean_tree(mat)
    nodes = tree.nodes
    links = tree.links

    output = nodes.new("ShaderNodeOutputMaterial")
    output.location = (600, 0)

    bsdf = _populate_pbr_branch(nodes, links, spec, offset_y=0)
    links.new(bsdf.outputs["BSDF"], output.inputs["Surface"])
    return mat


def build_ghost_material(name, spec):
    """创建阴影全透明、边缘轮廓清晰的无畸变半透明壳体透视材质。"""
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name=name)
    tree = _ensure_clean_tree(mat)
    nodes = tree.nodes
    links = tree.links

    output = nodes.new("ShaderNodeOutputMaterial")
    output.location = (760, 0)

    mix_shadow = _populate_ghost_branch(nodes, links, spec, offset_y=0)
    links.new(mix_shadow.outputs["Shader"], output.inputs["Surface"])
    return mat


def build_blendable_housing_material(name, pbr_spec, ghost_spec):
    """创建可在实体 PBR 与半透明 X-Ray 壳体之间平滑关键帧混合的材质，返回 (mat, xray_mix_node)。"""
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name=name)
    tree = _ensure_clean_tree(mat)
    nodes = tree.nodes
    links = tree.links

    pbr_bsdf = _populate_pbr_branch(nodes, links, pbr_spec, offset_y=280)
    ghost_mix = _populate_ghost_branch(nodes, links, ghost_spec, offset_y=-320)

    xray_mix = nodes.new("ShaderNodeMixShader")
    xray_mix.name = "XrayMix"
    xray_mix.label = "XrayMix"
    xray_mix.location = (820, 0)
    xray_mix.inputs["Fac"].default_value = 0.0
    links.new(pbr_bsdf.outputs["BSDF"], xray_mix.inputs[1])
    links.new(ghost_mix.outputs["Shader"], xray_mix.inputs[2])

    output = nodes.new("ShaderNodeOutputMaterial")
    output.location = (1040, 0)
    links.new(xray_mix.outputs["Shader"], output.inputs["Surface"])
    return mat, xray_mix


def build_studio_backdrop_material(name, studio_cfg):
    """创建无缝浅灰白棚拍背景材质。"""
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name=name)
    tree = _ensure_clean_tree(mat)
    nodes = tree.nodes
    links = tree.links

    output = nodes.new("ShaderNodeOutputMaterial")
    output.location = (320, 0)

    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (40, 0)
    _set_input(bsdf, "Base Color", _rgba(studio_cfg["color"]))
    _set_input(bsdf, "Metallic", 0.0)
    _set_input(bsdf, "Roughness", float(studio_cfg.get("roughness", 0.82)))
    _set_input(bsdf, "Specular IOR Level", float(studio_cfg.get("specular_ior_level", 0.12)))

    links.new(bsdf.outputs["BSDF"], output.inputs["Surface"])
    return mat


def build_material_library(materials_cfg):
    """根据 render_config['materials'] 构建完整材质字典。"""
    library = {}
    for mat_key, spec in materials_cfg.items():
        mat_type = spec.get("type", "pbr")
        if mat_type == "ghost":
            library[mat_key] = build_ghost_material(f"mat_{mat_key}", spec)
        else:
            library[mat_key] = build_pbr_material(f"mat_{mat_key}", spec)
    return library


def audit_materials(part_objects, expected_classes):
    """核查所有零件都绑定了有效材质且无缺失外部图像纹理。"""
    missing_material_parts = []
    pink_texture_issues = []
    present_classes = set()

    for part_id, obj in part_objects.items():
        if not obj.data.materials or obj.data.materials[0] is None:
            missing_material_parts.append(part_id)
            continue
        mat = obj.data.materials[0]
        mat_class = obj.get("material_class")
        if mat_class:
            present_classes.add(mat_class)
        if mat.node_tree is not None:
            for node in mat.node_tree.nodes:
                if node.type == "TEX_IMAGE":
                    img = node.image
                    if img is None or (img.source == "FILE" and not img.packed_file and not img.has_data):
                        pink_texture_issues.append(f"{part_id}:{mat.name}:{node.name}")

    unmapped_classes = sorted(set(expected_classes) - present_classes)
    return {
        "audited_part_count": len(part_objects),
        "missing_material_parts": missing_material_parts,
        "pink_texture_issues": pink_texture_issues,
        "unmapped_classes": unmapped_classes,
    }
