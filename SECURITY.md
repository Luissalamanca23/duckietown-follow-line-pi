# Seguridad

## Reportar vulnerabilidades o riesgos

Si encuentras una vulnerabilidad de software o un riesgo de seguridad física, abre un issue describiendo el problema y marca claramente el riesgo. Si involucra credenciales o información sensible, no publiques el secreto en el issue.

## Riesgos principales

- Movimiento inesperado de motores.
- Cámara o I2C bloqueados por procesos simultáneos.
- Cambios de calibración que aumenten velocidad o duty sin límites.
- Credenciales o datos privados subidos accidentalmente.

## Reglas de seguridad para cambios

- Mantener límites de duty y watchdog.
- Mantener modo `SIM`/desarmado por defecto.
- Probar con ruedas en el aire antes de probar en pista.
- No versionar `config/runtime.json`, `.env`, claves Wi-Fi, tokens ni logs privados.
