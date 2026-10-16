# TCC EnvSens: mudanças da versão 2.1

> Contexto para a IA que edita o texto do TCC (modelo UFES abnTeX2).
> Base: versão 2.0 do PDF (`TCC_Igor_Ferrari_Jensen.pdf`, 42 páginas).
> Data: 16/10/2026. Autor: Igor Ferrari Jensen.

---

## 0. Regras de escrita (valem para o documento todo)

1. **Retratar só o produto pronto** e explicar como ele funciona. Não contar a história do desenvolvimento.
2. **Não citar modos de operação** (não há "modo coleta" nem "modo produto" no texto). O firmware tem um modo interno de coleta, usado só para gerar dados e gráficos. Ele **não aparece** no TCC.
3. **Não mostrar versões antigas da IA** (V6.1, V7, V8). Descrever apenas o modelo final, como se fosse o único.
4. **Não usar valores de consumo de corrente nem de autonomia.** As medições feitas até agora foram sem o rádio e serviram só para melhorar o código. O capítulo de energia descreve as estratégias de forma qualitativa. Os números entram depois, medidos com o rádio.
5. **Não falar de ferramentas extras de software** (scripts de monitor, gravação, gráficos). Mostrar só o que foi feito, por meio de figuras e gráficos.
6. **Nenhum gráfico de resultado está pronto.** Todos os gráficos de resultado serão feitos depois, no laboratório. Onde houver resultado, deixar um marcador de pendência em vermelho descrevendo o gráfico esperado. Não inventar números de resultado.
7. **Público-alvo:** idosos em primeiro lugar, dentro do contexto mais amplo de pessoas vulneráveis no ambiente doméstico.
8. **Cores:** preto = texto do Igor (não alterar as palavras dele ao reorganizar); azul = texto novo da IA, para o Igor reescrever; vermelho = pendência.

---

## 1. Resumo, título e palavras-chave

- **Remover o Matter** do resumo. Ele não foi implementado e pode ficar só como trabalho futuro na conclusão.
- **Trocar o futuro pelo presente/passado.** Sai "pretende-se", "resultados esperados"; entra o que o dispositivo faz.
- **Incluir a detecção de risco pela voz** com IA executada na própria placa: o áudio nunca sai do aparelho.
- **Incluir a escuta adaptativa:** o microfone só fica ligado de forma contínua quando há som.
- **Título:** hoje destaca só o Thread. Sugestão: *"Dispositivo IoT de baixo consumo para monitoramento ambiental e detecção de risco pela voz com IA embarcada e rede Thread"* (o Igor decide).
- **Palavras-chave:** acrescentar "TinyML" e "Detecção de eventos acústicos".

## 2. Capítulo 1: Introdução

- Manter o foco em **idosos** (*aging in place*) e ampliar para **pessoas vulneráveis**.
- **Acrescentar um parágrafo de contribuição.** O dispositivo:
  - monitora o ambiente por **flags** calculadas a partir de **leituras periódicas** dos sensores, comparadas com a ABNT NBR 17037:2023;
  - detecta **situações de risco pela voz** com uma rede neural executada na própria placa, sem que o áudio saia do aparelho;
  - usa uma **escuta adaptativa**, que liga e desliga o microfone conforme o ambiente, para economizar bateria.
- **Justificar o que é "risco" para o público-alvo.** Grito, choro, pedido de socorro e fala com medo, dor ou tristeza podem indicar queda, mal-estar, agressão ou sofrimento.
- **Acrescentar um parágrafo de organização do texto** ("O Capítulo 2 apresenta...").
- Manter a pendência já anotada sobre a citação de Mattimore et al. (1997).

## 3. Capítulo 2: Fundamentação

- **2.2, corrigir a frase duplicada:** "o Thread já nasce compatível com o Matter, o Thread é uma das redes adotadas pelo Matter". Deixar só a segunda forma.
- **2.4, ajustar o argumento de energia.** O texto diz que o rádio é o maior consumidor. Neste dispositivo, manter o microfone ligado também é um custo grande, porque o processador não consegue dormir enquanto ele captura áudio. Basta uma frase que prepare a escuta adaptativa (sem números).
- **2.5 Trabalhos relacionados:** continua pendente (vermelho). Faltam de 3 a 5 sistemas e uma tabela comparativa: o que medem, se usam câmera, se processam áudio localmente e qual rede usam.

## 4. Capítulo 3: Visão geral do sistema

- **Figura 1 (diagrama de blocos):** no caminho "Monitoramento ambiental", trocar "Amostras a cada 500 ms → Médias da rajada de 10 s" por **"Leitura periódica (5 amostras) → médias → flags → lote"**. No caminho da voz, acrescentar o bloco **"Escuta adaptativa"** antes da janela de 1 s.
- **Tabela 1:**
  - **BMI160:** remover, ou marcar como "previsto, não montado";
  - **bateria:** "Li-Po 3,7 V, 3000 mAh", em vez de "a definir".
- **3.2 Hardware:** o GPIO19 nunca é desligado pelo firmware. Motivos:
  - o SGP41 perderia o aprendizado da linha de base;
  - os sensores poderiam ser alimentados indiretamente pelos pull-ups do I2C.
- **3.3 Produto final:** pendente (vermelho): fotos do case e da placa funcionando na bateria, a serem feitas no laboratório.
- **3.4 Software:** manter só KiCad, ESP-IDF, as bibliotecas dos sensores e o broker MQTT. Pode-se citar Python/TensorFlow para o treino da rede, sem mencionar scripts auxiliares.
- **3.5 Firmware, Tabela 2:** as tarefas continuam as mesmas. Na descrição da tarefa de sensores, trocar "leituras I2C e médias" por **"leituras periódicas, médias e flags"**.

## 5. Capítulo 4: Monitoramento ambiental (mudança principal)

O monitoramento funciona por **períodos** e **flags**. Substituir a descrição de "amostras a cada 500 ms, rajadas de 10 s e ciclo longo" pelo funcionamento abaixo.

**4.1 Coleta (reescrever):**
- **Leitura periódica:** a cada **2 minutos**, a tarefa de sensores faz uma leitura composta de **5 amostras a 2 Hz** (2,5 s).
  - Em cada amostra são lidos o DPS368, o VEML7700, o SHT40 e o AS7341, além do nível sonoro mais recente.
  - Ao fim, calcula a média de cada grandeza só com as amostras válidas.
  - Leituras com falha são descartadas e enviadas como nulas.
- **Flags:** calculadas a cada leitura (Tabela 3).
- **Variação de temperatura:** desvio padrão das médias das **últimas 5 leituras** (~10 min) acima de 1,0 °C.
- **VOC:** o SGP41 continua numa tarefa própria, **a cada 10 s exatos**, em baixo consumo (aquecedor ligado só na medição). A leitura periódica usa o último índice válido.
- **Envio em lote:** as leituras ficam guardadas na memória e são publicadas juntas a cada **5 leituras (10 min)**. Assim, o rádio é ligado uma vez para várias mensagens.
  - Cada mensagem leva a **idade da leitura** (`age_s`), para o painel posicionar o dado no tempo certo (o dispositivo não tem relógio real).
  - Se o envio falhar, as leituras continuam guardadas (até 15, cerca de 30 min) e saem no próximo envio.
- **Alertas de risco** não esperam o lote: são enviados na hora (Capítulo 6).
- O detalhamento por sensor (SHT40, DPS368, SGP41, VEML7700, AS7341, ICS-43434) continua válido.
- **Figura 3:** refazer com a nova escala de tempo:
  - uma leitura (5 amostras em 2,5 s);
  - leituras a cada 2 min;
  - lote a cada 10 min (5 leituras);
  - o SGP41 a cada 10 s em paralelo;
  - um alerta de risco saindo fora do lote.

**4.2 Limites (pequenas correções):**
- Corrigir a frase duplicada: "valor de acionamento indicado pela fabricante valor que a fabricante usa como exemplo para acionar um purificador de ar". Deixar só a segunda forma.
- Tabela 3, linha "Variação de temperatura": "desvio padrão > 1,0 °C nas **últimas 5 leituras**".
- As demais flags não mudam:
  - T 21–26 °C;
  - UR 35–65 %;
  - VOC ≥ 150 depois de 15 min;
  - escuro < 10 lx;
  - risco pela voz;
  - crítico.

**4.3 Resultados:** pendente (vermelho). Gráficos a fazer no laboratório:
- temperatura (SHT40 × DPS368) e umidade ao longo de algumas horas;
- resposta do VOC a um evento (hálito, álcool, cozinha);
- iluminância com a flag de escuro ao apagar a luz;
- comparação com instrumentos de referência e quantificação do autoaquecimento.

Remover a nota com os números do relatório de 06/10, porque eles serão refeitos.

## 6. Capítulo 5: Detecção de risco pela voz

- **5.1 a 5.7:** já descrevem o modelo final e podem ser mantidas. Não acrescentar comparação com modelos anteriores.
- **5.1:** a frase "a cada segundo, o dispositivo analisa o último segundo de áudio" deve ganhar a ressalva: **"enquanto a escuta está contínua (Seção 5.x)"**.
- **5.4:** a subtração da média do espectrograma fica como **escolha de projeto**: o nível da voz muda com a distância e com o microfone. Sem citar versões anteriores.
- **Nova seção: "Escuta adaptativa"** (sugestão: logo após 5.7). Conteúdo detalhado na seção 7 deste documento.
- **5.8 Desempenho do classificador:** manter a Tabela 6 (AUC). Pendente (vermelho): alarmes falsos por hora com os limiares atuais.
- **5.9 Desempenho embarcado:** pode-se acrescentar o uso de memória:
  - modelo de 29 KB na flash, lido direto dela, sem cópia para a RAM;
  - arena de 64 KB, com cerca de 37 KB usados;
  - firmware total de ~0,5 MB numa partição de 6 MB;
  - a RAM e o tempo de processamento, e não a flash, limitam o tamanho da rede.

  Pendente: tempo entre a detecção e a confirmação do alerta pelo broker (laboratório).
- **5.10 Decisões da IA em diferentes cenários:** pendente (vermelho). Gráficos a fazer no laboratório: probabilidade, votos e estado de risco ao longo do tempo em (i) ambiente silencioso, (ii) conversa normal e (iii) situação de risco. Idealmente com voz **ao vivo**, e não áudio tocado por celular.
- **5.11 Novas estratégias:** manter as ideias:
  - disparo imediato com uma janela ≥ 0,90;
  - combinar o áudio com os sensores ambientais;
  - mais gravações reais com a placa.

## 7. Nova seção: Escuta adaptativa (microfone liga/desliga)

**Motivação.** Enquanto o microfone está capturando áudio, o processador não consegue entrar em modo de sono, e esse é um dos maiores custos de energia do aparelho. Num ambiente doméstico, a maior parte do tempo é silêncio. Ouvir continuamente nesses períodos gasta bateria sem benefício.

**Funcionamento.**
1. **Nível de fundo.** A cada segundo, o dispositivo calcula a mediana do nível sonoro dos blocos de 32 ms. O nível de fundo acompanha essa mediana: desce rápido e sobe devagar (~50 s). Assim, ruídos constantes, como um ventilador, passam a fazer parte do fundo e não acordam o aparelho.
2. **Som.** Um segundo tem "som" quando pelo menos 4 blocos de 32 ms (~130 ms) ficam 6 dB ou mais acima do fundo.
3. **Interesse.** Um segundo com som em que a rede neural dá probabilidade ≥ 0,2, ou seja, algo que se parece com voz. A IA participa da decisão de manter o microfone ligado.
4. **Escuta contínua → ciclos.** Depois de 30 s sem interesse, e com pelo menos 15 s de escuta contínua, sem risco ativo, o microfone passa a ficar **3 s desligado e cerca de 1,25 s ligado**. Nesse intervalo, o processador dorme e a IA não roda. O histórico de votos é zerado, para que janelas de antes do sono não se somem às de depois.
5. **Ciclos → escuta contínua.** Se houver som no trecho ligado, o dispositivo volta à escuta contínua, e esse mesmo áudio segue para a IA.
6. **Com risco ativo, o microfone nunca é desligado.**

**Ganhos** (qualitativos, sem números de consumo):
- em silêncio o processador passa a maior parte do tempo dormindo, o que aumenta a autonomia da bateria;
- a rede neural só roda quando há algo para analisar;
- o fundo adaptativo evita que ruídos constantes mantenham o aparelho acordado;
- a decisão continua toda local: nenhum áudio é guardado ou transmitido.

**Riscos e limitações:**
- **Latência:** um evento que começa com o microfone desligado só é ouvido até ~3 s depois. Somada à votação (2 de 4 janelas), o alarme pode levar alguns segundos a mais que na escuta contínua.
- **Eventos muito curtos** (abaixo de ~130 ms acima do fundo), ou que caiam inteiramente no período desligado, podem passar despercebidos.
- **Sons abaixo do fundo** (um choro baixo num cômodo com ventilador) podem não acordar o aparelho.
- **Ambiente com conversa constante** mantém a escuta contínua e reduz o ganho de energia.
- A margem de 6 dB e os tempos (3 s, 15 s, 30 s) são um compromisso entre economia e tempo de resposta e podem ser ajustados.

**Figura sugerida:** um diagrama de estados (escuta contínua ⇄ escuta em ciclos, com as condições de transição) e uma linha do tempo do microfone ligado/desligado num período de silêncio seguido de fala. É um diagrama explicativo, não um resultado.

## 8. Capítulo 6: Comunicação Thread e alertas

- **6.1:** sem mudanças. Manter a pendência do print da rede com o dispositivo como *child*. O Sleepy End Device ainda vai ser validado no laboratório.
- **6.2, reescrever o início.** Em vez de "ao fim de cada rajada de 10 s", as leituras periódicas são publicadas **em lote a cada 10 min**, uma mensagem por leitura, cada uma com a idade da leitura (Seção 4.1).
  - **Tabela 7:** acrescentar "idade da leitura" ao grupo Identificação.
  - Acrescentar que, por o dispositivo ser dormente, a confirmação do broker só chega na próxima consulta ao pai (1 s). Por isso, o tempo de reenvio do QoS 1 foi ajustado para 5 s, para evitar mensagens duplicadas.
- **6.3:** sem mudanças.
- **6.4:** pendente (vermelho): taxa de entrega e latência, no laboratório.

## 9. Capítulo 7: Integração e demonstração

Sem mudanças, tudo pendente para o laboratório: Node-RED, ESPHome, dashboards e demonstração ao vivo.

## 10. Capítulo 8: Consumo energético (sem números)

- **Remover todos os valores de corrente e autonomia** do texto e das notas, inclusive as estimativas de 30–35 mA, 170 mA, 15–20 mA e a perda de 40 % no boost.
- **8.1 Gerenciamento de energia:** manter (DFS 40/160 MHz, light sleep automático, base de tempo de 1 kHz, pinos mantidos no sono, sensores sempre alimentados). Acrescentar os modos de baixo consumo dos sensores: SGP41 só com VOC, aquecedor ligado só na medição.
- **8.2 Escuta em ciclos:** substituir pelo texto da seção 7, ou deixar um resumo curto com referência à seção do Capítulo 5. **Apagar a nota vermelha** que diz que o modo quase nunca é ativado: o critério já foi corrigido.
- **Nova subseção "Leituras periódicas e envio em lote":** com uma leitura a cada 2 min, a tarefa de sensores fica parada entre as leituras e o chip pode dormir. O envio em lote liga o rádio uma vez a cada 10 min em vez de a cada leitura.
- **8.3 Rádio:** manter (Sleepy End Device, poll de 1 s, potência de 10 dBm), sem afirmar que o rádio é o maior consumidor.
- **8.4 Medições:** pendente (vermelho): consumo médio do produto completo, com o rádio, medido no laboratório (silêncio, conversa, envio em lote, alerta) e a autonomia estimada com a bateria de 3000 mAh.

## 11. Capítulo 9: Conclusão

Atualizar a lista de limitações da nota.

**Sai:**
- "consumo não medido";
- o Thread desligado por brownout, se o teste no laboratório funcionar.

**Entram:**
- consumo com o rádio ainda a medir;
- latência de alguns segundos imposta pela escuta adaptativa;
- áudios de risco dos testes tocados por celular, e não ao vivo;
- fala em português ainda pouco separada pela IA;
- temperatura sem calibração contra referência;
- som sem ponderação A;
- ausência de sensores de CO₂ e material particulado;
- broker sem TLS nem autenticação;
- sem horário real (a idade da leitura compensa em parte).

**Trabalhos futuros:**
- mais gravações reais;
- disparo imediato com uma janela muito alta;
- combinar o áudio com os sensores;
- histerese nas flags;
- SNTP;
- integração ao Matter.

## 12. Parâmetros do produto (referência rápida)

| Item | Valor |
|---|---|
| Leitura dos sensores | a cada 2 min, 5 amostras a 2 Hz |
| Envio dos dados | lote de 5 leituras a cada 10 min, com `age_s`; até 15 guardadas |
| SGP41 (VOC) | a cada 10 s, baixo consumo, NOx desativado |
| Flags | T 21–26 °C; UR 35–65 %; VOC ≥ 150 após 15 min; escuro < 10 lx; variação de T > 1,0 °C (desvio das últimas 5 leituras); risco pela voz; crítico |
| IA | log-mel 49×32 (ponto fixo) + DS-CNN INT8, 12 401 parâmetros, 29 216 bytes; ~285 ms por janela de 1 s |
| Decisão | liga com 2 de 4 janelas ≥ 0,75; mantém com ≥ 0,70 |
| Escuta adaptativa | som = 4 blocos ≥ fundo + 6 dB; interesse = som + p ≥ 0,2; ciclos após 30 s sem interesse (mínimo 15 s contínuos); 3 s desligado / ~1,25 s ligado |
| Alerta | na hora, tópico `sensors/alert`, QoS 1, fila de 8, reenvio até confirmação |
| Thread | Sleepy End Device, poll de 1 s, TX 10 dBm, reenvio MQTT em 5 s |
| Memória | modelo na flash; arena de 64 KB (~37 KB usados); firmware ~0,5 MB |
| GPIO19 | placa de sensores sempre alimentada |
