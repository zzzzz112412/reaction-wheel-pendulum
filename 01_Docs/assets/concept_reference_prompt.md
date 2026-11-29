# Concept Reference Image Prompt

Target output path:

```text
01_Docs/assets/concept_reference.png
```

Recommended generator:

```text
gpt-image-2
```

Recommended output:

```text
2048x1152 PNG, 16:9 landscape
```

## Prompt

The generator-ready plain text prompt is also stored in:

```text
concept_reference_prompt.txt
```

Use case: product-mockup
Asset type: engineering concept reference image for Project_Hubless_Pendulum
Primary request: Macro industrial design photography of Project Hubless, presented as a modern, minimalist kinetic art piece, showing the entire swinging arm mechanism from a head-on, face-on view.
Scene/backdrop: Minimalist workshop background with a clean wooden workbench edge, cinematic soft light, deep depth of field.
Subject: A single-axis reaction wheel self-balancing robot with a hubless pivot, ESP32 controller, visible bearing, angled pendulum arm, and coplanar top actuator assembly.
Style/medium: Photorealistic macro industrial design photography, modern minimalist kinetic art object, premium prototype documentation.
Composition/framing: 16:9 landscape, head-on face-on view, full mechanism visible, pendulum arm at approximately 120 degrees, unified flat top motor and brass halo assembly facing directly toward the viewer.
Lighting/mood: Cinematic soft studio light, controlled reflections, polished brass highlights against matte black 3D printed plastic.
Materials/textures: Textured matte black FDM 3D printed plastic with visible layer lines, polished brass floating halo ring, clean wood workbench, simplified PCB traces, neatly bundled colorful wires.
Constraints: The base must retain the form of a robust G-clamp secured tightly to the bench edge with one large wing screw and thick washers. The pivot mount is integrated into an elevated printed frame. The centerless thin-section ball bearing is large, visible, and presented head-on. The black inner sleeve and AS5600 encoder are coaxially aligned. The ESP32 board and wires pass through the hollow center. The entire top actuator assembly must be a unified flat coplanar circular plane facing the viewer. The brushless motor is integrated into the central hub of the flat circle. A polished brass floating halo ring surrounds the motor hub and is perfectly coplanar with it.
Avoid: No diagonal or side-mounted motor installation angles. No extra arms. No exploded view. No text, labels, watermark, logo, or unrealistic floating electronics. Do not crop off the clamp, pivot bearing, top wheel, or pendulum arm.

## Original User Prompt

```text
Macro industrial design photography of Project Hubless, presented as a modern, minimalist kinetic art piece, showing the entire swinging arm mechanism from a head-on, face-on view. Base: (Retaining the perfect form) A textured, matte black 3D printed (FDM layer lines visible) robust G-clamp, secured tightly to a clean wooden workbench edge with one large wing screw and thick washers. Pivot Mount: Integrated into the elevated 3D printed frame, the large, visible centerless thin-section ball bearing (image_5.png style) is presented head-on. The black inner sleeve and AS5600 encoder are coaxially aligned. The ESP32 board (simplified traces) and neatly bundled colorful wires (image_0.png style) pass through the hollow center. Top Assembly (Crucial Simplification for Coplanarity): The single arm extends to the top, where the entire actuator assembly is integrated into a unified, flat, coplanar circular plane that faces the viewer. The brushless motor is seamlessly integrated into the central hub of this flat circle. Surrounding the motor hub, a polished brass "floating halo" ring is perfectly coplanar, all in the same vertical plane that faces the viewer. No over-specified motor installation angles, just a single, flat assembly. Composition: The pendulum arm is depicted at a swinging angle (e.g., 120 degrees), presenting its unified, flat top assembly (motor and face-on brass halo) directly to the viewer. The brass halo reflects light, contrasting with the matte black printed plastic and simplified circuit board. Minimalist background, cinematic soft light, deep depth of field. --ar 16:9 --v 6.0 --style raw
```


Latest arm-end flywheel correction: the single pendulum arm must terminate in the reaction flywheel assembly. The flywheel center is at the arm tip, rigidly connected with no gap; the top circle is not a separate decorative disk.
