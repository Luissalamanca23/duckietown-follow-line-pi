# Contribuir a Duckietown Follow Line Pi

¡Gracias por querer colaborar! Este proyecto combina software, visión computacional y hardware real, así que valoramos mucho los cambios pequeños, bien explicados y probados.

## Modelo de colaboración

Usamos el flujo estándar de GitHub:

```text
fork -> rama propia -> commits pequeños -> Pull Request -> revisión -> merge
```

No necesitas acceso de escritura al repositorio principal. Puedes hacer fork y abrir Pull Requests desde tu cuenta.

## Antes de empezar

1. Lee el README.
2. Revisa [`docs/SAFETY.md`](docs/SAFETY.md).
3. Si tu cambio toca motores, cámara, LEDs u OLED, explica claramente cómo lo probaste.
4. Si no tienes hardware, puedes contribuir con documentación, pruebas sin hardware, UI, refactors seguros o simulación.

## Ramas

Usa nombres descriptivos:

| Tipo | Ejemplo |
|---|---|
| Feature | `feat/mejorar-web-telemetria` |
| Bugfix | `fix/no-line-stop-policy` |
| Docs | `docs/guia-calibracion-luz-dia` |
| Tests | `test/route-manager-edge-cases` |
| Refactor | `refactor/separar-driver-motores` |

## Commits

Preferimos commits pequeños con mensajes tipo Conventional Commits:

```bash
git commit -m "docs: add calibration guide for low light"
git commit -m "fix: stop motors when camera frame fails"
git commit -m "test: cover return-to-base route restore"
```

## Verificaciones mínimas

Antes de abrir un PR corre:

```bash
python3 -m compileall .
python3 tools/test_d1_flow.py
```

O simplemente:

```bash
make test
```

Si tu cambio usa hardware real, agrega evidencia adicional en el PR:

- video corto,
- logs,
- capturas de la web,
- valores HSV/cinemática usados,
- pista/iluminación/cámara.

## Checklist para Pull Requests

Incluye esto en tu PR:

- [ ] El cambio es pequeño y enfocado.
- [ ] Expliqué qué problema resuelve.
- [ ] Corrí `make test` o expliqué por qué no aplica.
- [ ] No agregué secretos, IPs privadas, credenciales ni archivos `.env`.
- [ ] Si toca motores, probé primero con ruedas en el aire.
- [ ] Si cambié calibración, documenté el hardware/pista/iluminación.
- [ ] Actualicé documentación si cambió el uso esperado.

## Qué cambios son bienvenidos

- Mejoras a documentación y tutoriales.
- Tests de lógica sin hardware.
- Mejoras a seguridad del lazo de control.
- Herramientas de calibración y diagnóstico.
- Refactors que separen hardware de lógica.
- Scripts para instalación en Raspberry Pi.
- Issues reproducibles con logs/fotos.

## Qué evitar

- Subir credenciales, tokens, claves Wi-Fi o `.env`.
- Subir videos/fotos pesadas sin necesidad.
- Cambiar muchas cosas no relacionadas en un solo PR.
- Mezclar formateo masivo con cambios de comportamiento.
- Aumentar velocidades por defecto sin justificación y pruebas.
- Quitar protecciones de seguridad sin discusión previa.

## Cómo reportar bugs

Abre un issue con:

- hardware usado,
- versión de Raspberry Pi OS/Debian,
- cámara,
- pista/iluminación,
- comando ejecutado,
- logs relevantes,
- qué esperabas que pasara,
- qué pasó realmente.

## Estilo de código

- Python simple y legible.
- Evita dependencias nuevas si no son necesarias.
- Mantén la lógica de hardware aislada de la lógica testeable.
- Documenta el **por qué** de calibraciones o decisiones no obvias.
- Prefiere constantes configurables en `config/config.py`.

## Seguridad del hardware

Cualquier PR que toque control de motores debe tratar la seguridad como requisito principal: watchdog, límites de duty, modo simulado, paro ante errores y pruebas con ruedas en el aire.
