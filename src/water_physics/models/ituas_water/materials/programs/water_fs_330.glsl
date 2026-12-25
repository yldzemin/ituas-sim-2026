#version 330

uniform sampler2D bumpMap;
uniform samplerCube cubeMap;
uniform vec4 waves[80];         // genlik, kx, ky, faz (merkezde)
uniform int count;
uniform vec4 bounds;            // suyun gorunecegi dikdortgen: merkez x, y, yari boylar
uniform vec3 deepColor;
uniform vec3 shallowColor;
uniform vec3 toSun;
uniform vec2 wind;
uniform float time;

const vec3 horizon = vec3(0.60, 0.62, 0.66);        // gokyuzu dokusunun ufuk rengi (dogrusal)
const vec3 shore = vec3(0.030, 0.045, 0.022);       // kiyidaki agaclarin rengi

in block
{
  vec2 local;
  vec3 position;
  vec3 eye;
} inPs;

out vec4 fragColor;

vec2 ripple(vec2 _p, float _size, vec2 _drift)
{
  return texture(bumpMap, (_p - time * _drift) / _size).xy * 2.0 - 1.0;
}

void main()
{
  vec2 p = inPs.position.xy;
  vec2 stepX = dFdx(inPs.local), stepY = dFdy(inPs.local);
  vec2 q = p - bounds.xy;
  if (abs(q.x) > bounds.z || abs(q.y) > bounds.w)
    discard;
  float range = length(inPs.eye);
  float speed = length(wind);
  vec2 along = speed > 0.05 ? wind / speed : vec2(1.0, 0.0);
  vec2 side = vec2(-along.y, along.x);

  // Dalga egimi. Bir piksele sigmayacak kadar kisa gorunen dalgalar cizilmez, yuzey puruzune eklenir
  vec2 slope = vec2(0.0);
  float curl = 0.0;             // tepe dikligi (dusey ivme / g)
  float hidden = 0.0;           // cizilmeyen dalgalarin egim varyansi
  for (int i = 0; i < count; ++i)
  {
    vec2 k = waves[i].yz;
    float a = waves[i].x, n = length(k);
    float seen = 1.0 - smoothstep(0.8, 2.6, max(abs(dot(k, stepX)), abs(dot(k, stepY))));
    float phase = waves[i].w + dot(k, inPs.local);
    slope -= seen * a * k * sin(phase);
    curl += seen * a * n * cos(phase);
    hidden += 0.5 * a * a * n * n * (1.0 - seen * seen);
  }

  // Fizik izgarasindan kucuk kilcal dalgalar: yalnizca goruntu, ruzgarla artar
  float rough = 0.02 + 0.016 * min(speed, 12.0);
  vec2 small = ripple(p, 1.9, 0.22 * along + 0.05 * side)
             + ripple(p.yx, 0.83, 0.15 * along.yx - 0.07 * side.yx)
             + 0.8 * ripple(p, 7.3, 0.55 * along);
  float near = 1.0 / (1.0 + range * 0.02);
  slope += rough * small * near;
  hidden += 0.35 * rough * rough * (1.0 - near * near);
  vec3 N = normalize(vec3(-slope, 1.0));

  vec3 E = normalize(inPs.eye);
  // Puruzlu yuzey siyirma bakista ortalama olarak goze dogru yatik gorunur
  float facing = clamp(sqrt(pow(max(dot(-E, N), 0.0), 2.0) + 0.5 * hidden), 0.0, 1.0);
  float fresnel = 0.02 + 0.98 * pow(1.0 - facing, 5.0);
  fresnel = min(fresnel, 0.85);

  vec3 R = reflect(E, N);
  R.z = abs(R.z) + 1.2 * sqrt(hidden);              // ufkun altini yansitma; puruz yansimayi yukari kaydirir
  R = normalize(R);
  vec3 sky = pow(texture(cubeMap, vec3(R.x, R.y, -R.z)).rgb, vec3(2.2));   // sRGB -> dogrusal
  sky = mix(horizon, sky, smoothstep(0.0, 0.25, R.z));

  // Kiyidaki agaclarin yansimasi: yansiyan isin su sinirini agac boyundan alcakta gecerse agac gorunur
  vec2 edge = (bounds.zw - q * sign(R.xy)) / max(abs(R.xy), vec2(1e-4));
  float height = R.z * min(edge.x, edge.y);
  float crown = 4.0 * ripple(normalize(R.xy + vec2(1e-6)) * 40.0, 23.0, vec2(0.0)).x;      // agac boylari esit degil
  sky = mix(shore, sky, smoothstep(13.0, 21.0, height + crown));

  // Suyun kendi rengi: dik bakista koyu; tepelerde isik suyun icinden gecer
  float lit = clamp(0.35 + 0.65 * dot(N, toSun), 0.0, 1.0);
  float through = clamp(0.35 + 2.2 * max(curl, 0.0) + 0.5 * (1.0 - facing), 0.0, 1.0);
  vec3 body = mix(deepColor, shallowColor, through) * (0.45 + 0.75 * lit);

  vec3 color = mix(body, sky, fresnel);

  // Gunes parlamasi: puruzlulukle genisler, toplam parlaklik ayni kalir
  float sharp = mix(700.0, 90.0, clamp(speed / 12.0 + range * 0.01, 0.0, 1.0));
  float shine = 1.0 / (1.0 / sharp + 2.0 * hidden);
  color += vec3(1.0, 0.95, 0.85) * pow(max(dot(R, toSun), 0.0), shine) * 1.4 * shine / sharp;

  // Kirilmaya yakin tepelerde kopuk
  float noise = 0.5 + 0.5 * ripple(p, 1.1, 0.2 * along).x * ripple(p.yx, 0.37, 0.1 * side).y;
  float foam = smoothstep(0.30, 0.55, curl + 0.18 * (noise - 0.5)) * smoothstep(0.35, 0.65, noise);
  color = mix(color, vec3(0.88, 0.92, 0.93) * (0.55 + 0.5 * lit), 0.85 * foam);

  // Uzakta ufukla kaynasma
  float haze = 1.0 - exp(-pow(range / 1500.0, 2.0));
  color = mix(color, horizon, haze);

  fragColor = vec4(color, 1.0);
}
