# Subir la app a TestFlight

El proceso está en `.github/workflows/testflight.yml`: compila con Xcode 26, firma y sube. Los pasos 1 a 5 se hacen una sola vez.
**Las claves se ponen solo en los secretos de GitHub.** El repositorio es público: nunca en un archivo, en un commit ni en un chat.

1. **Cuenta:** Apple Developer Program, 99 USD al año. Con un Apple ID gratuito no hay TestFlight.
2. **Identificador:** en developer.apple.com › Certificates, Identifiers & Profiles › Identifiers › + › App IDs › App. Tipo *Explicit*, por ejemplo `com.tunombre.escaner3d`. No hace falta marcar ninguna capacidad.
3. **Ficha de la app:** en App Store Connect › Apps › + › Nueva app. Plataforma iOS, un nombre que no esté cogido, ese identificador, y en SKU lo que quieras (`escaner3d`).
4. **Clave:** App Store Connect › Usuarios y acceso › Integraciones › API de App Store Connect › Claves de equipo › +. Rol **Admin**: es el que puede crear el certificado al firmar. El `.p8` solo se descarga una vez.
5. **GitHub:** repositorio › Settings › Secrets and variables › Actions.

| Dónde | Nombre | Qué es |
|---|---|---|
| Secrets | `ASC_KEY_ID` | Identificador de la clave (10 caracteres) |
| Secrets | `ASC_ISSUER_ID` | Issuer ID, encima de la lista de claves |
| Secrets | `ASC_KEY_P8` | Todo el contenido del `.p8`, con las líneas BEGIN y END |
| Secrets | `APPLE_TEAM_ID` | Team ID, en developer.apple.com › Membership details |
| Variables | `BUNDLE_ID` | El identificador del paso 2 |

6. **Subir:** Actions › TestFlight › Run workflow. En `colmap`, `52119182748` para incluir COLMAP. Sin los secretos solo ensaya. El número de compilación sube solo; la versión sale de `ios/project.yml`.
7. **Instalar:** App Store Connect › tu app › TestFlight › Pruebas internas › + grupo, y añádete. Se instala con la app TestFlight. Cada compilación caduca a los 90 días.

Va marcada **solo para pruebas internas** (`testFlightInternalTestingOnly`): no se puede ofrecer a probadores externos ni publicar en la App Store. Es para uso propio.

Si se filtra una clave: App Store Connect › Integraciones › Revocar, y crear otra.
