#version 330
// Su yuzeyi: fizikteki dogrusal dalga toplami (hydro/Environment.cc, SeaState) ile ayni.
// Burada yalnizca yukseklik hesaplanir; egim her pikselde ayrica bulunur (water_fs_330.glsl).

in vec4 vertex;                 // xy: merkeze gore konum
in vec4 uv0;                    // x: yerel izgara araligi

uniform mat4 worldviewproj_matrix;
uniform vec3 camera_position_object_space;
uniform vec4 waves[80];         // genlik, kx, ky, faz (merkezde)
uniform int count;
uniform vec2 center;
uniform float level;

out block
{
  vec2 local;                   // merkeze gore konum
  vec3 position;
  vec3 eye;
} outVs;

out gl_PerVertex
{
  vec4 gl_Position;
};

void main()
{
  float z = 0.0;
  for (int i = 0; i < count; ++i)
  {
    // Izgaranin gosteremeyecegi kadar kisa dalgalar titresim yapmasin diye yukseklikten cikarilir
    float a = waves[i].x * (1.0 - smoothstep(0.9, 2.0, length(waves[i].yz) * uv0.x));
    z += a * cos(waves[i].w + dot(waves[i].yz, vertex.xy));
  }
  vec3 p = vec3(center + vertex.xy, level + z);
  outVs.local = vertex.xy;
  outVs.position = p;
  outVs.eye = p - camera_position_object_space;
  gl_Position = worldviewproj_matrix * vec4(p, 1.0);
}
