# EnvSens Casa — arquitetura

Branch de firmware: `develop/igor` (placa principal, ESP32-C6).
Hub: repositório `Esp32_c5Router` (ESP32-C5).
App: projeto Flutter novo (`envsens_app`), primeiro para Windows, depois celular.

Este documento é o mapa do sistema. Cada parte (C6, C5, app) segue o contrato
MQTT da seção 4; enquanto o contrato for respeitado, as partes evoluem
separadas.

---

## 1. Visão geral

```
                 Thread (802.15.4)            Wi-Fi 5 GHz (rede de casa)
 ┌─────────────┐   2.4 GHz    ┌──────────────────────────┐        ┌──────────────┐
 │  EnvSens C6 │ ───────────► │        Hub ESP32-C5      │ ◄────► │  App Flutter │
 │  sensores   │   MQTT       │ - líder da rede Thread   │  MQTT  │  PC (depois  │
 │  IA áudio   │ ◄─────────── │ - broker MQTT            │        │  celular)    │
 │  IA ambiente│   comandos   │ - controle do ar (Gree)  │        └──────────────┘
 └─────────────┘              │ - regras/automação       │
   na tomada                  │ - ponte para a nuvem     │──┐  UDP 7000 (rede local)
                              └──────────────────────────┘  └──► Ar Gree (Wi-Fi)
                                  USB no PC (energia + log)
                                        │ TLS (só tópicos escolhidos)
                                        ▼
                              ┌──────────────────────────┐
                              │ Broker na nuvem (remoto) │ ◄──── App fora de casa
                              └──────────────────────────┘
```

**Regra de ouro:** o C6 só mede, entende o ambiente e avisa. Quem decide e
age (ar, automações, rede, nuvem) é o C5. O app só mostra e manda pedidos.

---

## 2. Papéis

### 2.1 EnvSens C6 (`develop/igor`)
- Na tomada: sem light sleep, CPU fixa, Thread com rádio sempre ouvindo
  (Minimal End Device), MQTT com keepalive.
- Sensores lidos sem parar (bursts de 10 s, um envio por burst).
- IA de áudio sempre rodando (sem escuta em ciclos).
- IA de ambiente embarcada (seção 6): entende temperatura, umidade e VOC,
  aprende o padrão da casa e publica *insights*.
- Rede: a do C5 (`APP_TESTE_CASA 1`).

### 2.2 Hub ESP32-C5 (`Esp32_c5Router`)
- **Thread:** forma e lidera a rede da casa (já funciona).
- **Wi-Fi:** conecta na rede de casa em **5 GHz**. O 802.15.4 do Thread usa
  2,4 GHz; com o Wi-Fi em 5 GHz os dois rádios do C5 deixam de disputar a
  mesma faixa. É a principal vantagem do C5 de banda dupla aqui.
- **Broker MQTT** (Mosquitto do ESP, já funciona): atende o C6 pelo Thread e o
  app pelo Wi-Fi. Fica ligado o tempo todo, alimentado pela USB do PC.
- **Ar-condicionado Gree:** cliente do protocolo local da Gree (seção 5).
- **Automação:** regras simples no próprio C5 (ex.: umidade alta → modo
  desumidificar), configuráveis pelo app.
- **Hora:** pega a hora por NTP pelo Wi-Fi e publica em `hub/time`, para
  todos usarem hora real nos dados.
- **Ponte para a nuvem:** repassa tópicos escolhidos para um broker na
  internet, para o app funcionar fora de casa (seção 7).
- **USB no PC:** energia e log. Pode servir também de canal de emergência
  (configurar Wi-Fi pela serial).

### 2.3 App Flutter (`envsens_app`)
- Um código só para Windows, Linux, Android e iPhone.
- Conecta no broker do C5 em casa e no da nuvem fora de casa (troca
  automática).
- Guarda histórico local (SQLite), mostra gráficos, controla o ar, lista
  alertas e *insights*, ajusta limites e regras.

---

## 3. Fluxo de dados

1. C6 mede (10 s) → publica `envsens/sala/state`.
2. IA de ambiente do C6 detecta algo → publica `envsens/sala/insight`.
3. IA de áudio detecta risco → publica `envsens/sala/alert` na hora.
4. C5 recebe tudo, carimba a hora real, aplica regras (pode mandar comando ao
   ar) e repassa à nuvem o que for remoto.
5. App assina `envsens/#`, `ac/#`, `hub/#`; manda pedidos em `ac/<id>/set` e
   `envsens/<id>/config`.

---

## 4. Contrato MQTT v2

Prefixo por tipo de dispositivo e id curto do cômodo/aparelho.
JSON em UTF-8. Hora em `ts` (Unix, segundos) quando conhecida.

| Tópico | Quem publica | Retain | QoS | Conteúdo |
|---|---|---|---|---|
| `envsens/<id>/state` | C6 | não | 0 | leitura a cada burst (10 s) |
| `envsens/<id>/alert` | C6 | não | 1 | início/fim de risco de áudio |
| `envsens/<id>/insight` | C6 | não | 1 | evento/anomalia/sugestão da IA de ambiente |
| `envsens/<id>/status` | C6 (LWT) | sim | 1 | `online` / `offline` |
| `envsens/<id>/config` | app | sim | 1 | limites, nome do cômodo, liga/desliga IA |
| `ac/<id>/state` | C5 | sim | 1 | estado do ar (liga, modo, setpoint, ventilador, temp interna do ar) |
| `ac/<id>/set` | app / C5 (regras) | não | 1 | comando (mesmos campos do state) |
| `hub/status` | C5 (LWT) | sim | 1 | `online` / `offline`, versão, RSSI Wi-Fi |
| `hub/time` | C5 | sim | 0 | hora atual (a cada minuto) |
| `hub/rules` | app | sim | 1 | regras de automação |

### `envsens/<id>/state`
```json
{"ts":1765900000,"up":123456,"t":25.4,"rh":61.2,"p":1013.2,"lux":140,
 "db":52.1,"voc":110,"nox":1,"dew":17.4,"hi":25.9,"spec":[56,75,92,122,125,134,160,189],
 "ai_audio":{"p":0.05,"avg":0.05,"risk":false},
 "ai_env":{"comfort":"ok","mold_risk":0.2,"anomaly":0.4}}
```
Campos curtos de propósito: menos bytes no Thread.

### `envsens/<id>/insight`
```json
{"ts":1765900000,"kind":"event","code":"window_open","conf":0.8,
 "msg":"Queda rápida de temperatura e umidade: janela aberta?"}
```
`kind`: `event` (algo aconteceu), `anomaly` (fora do padrão da casa),
`tip` (sugestão). O `code` é estável (o app traduz/agrupa); o `msg` é só para
exibição rápida.

### `ac/<id>/set`
```json
{"power":true,"mode":"cool","setpoint":24,"fan":"auto","swing":false}
```
`mode`: `auto` `cool` `dry` `fan` `heat`.

Compatibilidade: enquanto o app novo não existir, o C6 continua publicando
também em `sensors/data` e `sensors/alert` (formato antigo), para o Node-RED
não quebrar. Desligar depois.

---

## 5. Ar-condicionado Gree (Wi-Fi)

Os ares Gree com Wi-Fi (app Gree+) falam um protocolo local em **UDP porta
7000**, em JSON criptografado com AES. Há duas versões de criptografia: v1
(AES-128-ECB) e v2 (AES-128-GCM, firmwares de módulo mais novos). Há
implementações abertas (gree-remote, integração Gree do Home Assistant,
homebridge) que servem de referência para portar ao C5.

Fluxo:
1. **Scan:** broadcast na rede → o ar responde com MAC e versão.
2. **Bind:** pede a chave do aparelho (criptografada com a chave genérica).
3. **Status/comando:** pacotes `pack` com campos como `Pow`, `Mod`,
   `SetTem`, `WdSpd`, `SwUpDn`, `TemSen` (temperatura que o próprio ar lê).

Requisitos e riscos:
- O ar precisa estar na rede Wi-Fi de casa (configurado uma vez pelo app
  Gree+) e na mesma sub-rede que o C5.
- Alguns modelos/firmwares mais novos são só nuvem. Confirmar assim que o ar
  for instalado: um scan na porta 7000 resolve a dúvida em minutos.
- Plano B se não responder localmente: LED infravermelho no C5 imitando o
  controle remoto (protocolo IR da Gree é conhecido).

O C5 guarda a chave do ar no NVS depois do primeiro bind e publica
`ac/<id>/state` sempre que algo muda (e a cada 30 s).

---

## 6. IA de ambiente embarcada (C6)

Objetivo: entender temperatura, umidade e VOC da casa, aprender o padrão
normal e avisar/sugerir. Em camadas, da mais simples à mais "IA":

1. **Índices físicos** (todo burst): ponto de orvalho, umidade absoluta,
   índice de calor, faixa de conforto, **risco de mofo** (UR alta por muito
   tempo ou ponto de orvalho perto da temperatura de superfícies frias).
2. **Linha de base adaptativa:** média e variação aprendidas por **hora do
   dia** (24 faixas) para T, UR e VOC, com média móvel exponencial. Fica no
   NVS, sobrevive a reinícios. Desvio grande da linha de base = `anomaly`.
3. **Detector de eventos** pela forma da curva nos últimos minutos:
   - janela aberta (T e UR caem rápido);
   - banho/cozinha (UR sobe rápido, VOC pode subir);
   - ar ligado (T cai, UR cai);
   - ventilação ruim (VOC sobe e não volta).
4. **Previsão curta** (15–30 min) de T e UR por regressão sobre a tendência:
   permite ao C5 ligar o ar antes de passar do limite.
5. **Modelo aprendido (TinyML)**, depois de 2–4 semanas de dados reais da
   casa: autoencoder pequeno treinado no PC com o histórico do app, rodando
   no C6 como detector de anomalias. Mesma cadeia já usada na IA de áudio.

As camadas 1–4 rodam com poucos KB de RAM e não precisam de dados de
treino: funcionam no primeiro dia e ficam melhores com o tempo. A camada 5
usa os dados que as outras ajudaram a juntar.

**Ideias e sugestões em texto** (o "me dê ideias"): o C6 manda códigos
(`tip`) simples; o app pode, opcionalmente, mandar um resumo semanal dos
dados a um modelo de linguagem para gerar recomendações mais elaboradas.

---

## 7. Acesso fora de casa

O broker do C5 só é visível dentro da rede de casa. Para o celular receber
dados fora dela sem VPN:

- **Recomendado — ponte MQTT na nuvem:** o C5 abre uma conexão TLS para um
  broker na internet (plano gratuito de HiveMQ Cloud ou EMQX Serverless) e
  repassa só os tópicos escolhidos (`state`, `alert`, `insight`, `ac/state`)
  e recebe `ac/<id>/set`. O app usa o broker local em casa e o da nuvem fora,
  com o mesmo contrato.
- Alternativa — Tailscale: funciona, mas o C5 não roda Tailscale; precisaria
  do PC ligado como ponte.

Segurança: usuário/senha próprios por dispositivo, TLS obrigatório, e os
comandos do ar só aceitos de usuários autorizados (ACL no broker da nuvem).
Senhas e chaves nunca no git: ficam no NVS (configuradas pela serial ou
pelo app).

---

## 8. Roteiro

- [x] Branch `develop/igor`: sem economia de bateria, rede de casa.
- [ ] C6: contrato v2 (`envsens/<id>/...`), LWT `status`, mantendo os tópicos
      antigos em paralelo.
- [ ] C5: Wi-Fi 5 GHz + NTP + broker acessível na rede de casa + `hub/status`.
- [ ] App Flutter: esqueleto Windows, conexão MQTT, painel ao vivo.
- [ ] C6: IA de ambiente camadas 1–3.
- [ ] Ar instalado: scan/bind Gree no C5, `ac/<id>/state` e `/set`.
- [ ] App: tela do ar, histórico (SQLite), alertas e insights.
- [ ] C5: regras de automação + camada 4 (previsão) usada pelas regras.
- [ ] Nuvem: ponte MQTT TLS + perfil remoto no app.
- [ ] App no celular (Android primeiro).
- [ ] IA camada 5 (TinyML) com os dados coletados.
