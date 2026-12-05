# Roteiro de Apresentação — Defesa de TCC (Fácil de Falar e Entender | Máx. 30 min)

**Trabalho:** *Sistema Autônomo de Captura de Objetos por VANTs Utilizando* Visual Servoing  
**Autor:** Gabriel Queiroz Teles (Ciência da Computação — IDP)  
**Orientadora:** Ma. Patrícia da Silva Oliveira (IDP)  
**Banca Avaliadora:** Dr. Luís Felipe Serra Cadiz (IDP) e Me. Gilberto de Oliveira Costa (UnB)  
**Slides:** [Apresentacao_TCC_Gabriel_Teles.pptx](file:///home/gabriel/Projetos/Projeto-de-Pesquisa-1-IDP/Apresentacao/Apresentacao_TCC_Gabriel_Teles.pptx) (`47 slides`)  
**Tempo Planejado:** **28 min 00 s** (margem confortável de **2 minutos** abaixo do limite de 30 minutos).

> **Como usar este roteiro:** Cada tópico e cada figura principal possuem seu **slide dedicado e bem espaçado**, permitindo trocar os slides em ritmo natural (`~25–65 s` por lâmina) enquanto você explica em **português falado**, simples e direto. Os slides não possuem índices de página e exibem no rodapé as referências citadas naquela lâmina. Todos os números, citações e conclusões respeitam estritamente a monografia final.

---

## Mapa Rápido de Ritmo (Checkpoints)

| Bloco da Monografia | Slides | Horário | Duração | Checkpoint |
| :--- | :---: | :---: | :---: | :--- |
| **Abertura e 1. Introdução** | `01–06` | `00:00 – 03:20` | `03:20` | Terminar Intro até `~03:25` |
| **2. Revisão de Literatura** | `07–17` | `03:20 – 09:30` | `06:10` | Entrar na Metodologia em `~09:30` |
| **3. Metodologia *(Ênfase)*** | `18–29` | `09:30 – 18:30` | `09:00` | Entrar nos Resultados em `~18:30` |
| **4. Resultados e Discussão *(Ênfase)*** | `30–40` | `18:30 – 25:35` | `07:05` | Chegar à Conclusão em `~25:35` |
| **5. Conclusão e Encerramento** | `41–47` | `25:35 – 28:00` | `02:25` | Fechar com `~2 min` de folga |

---

## Bloco 1: Abertura e Introdução (`00:00 – 03:20`)

### Slide 01 — Capa (`00:00 – 00:35` | `0:35`)
> *[Sorria, olhe para a banca e apresente com calma.]*

"Bom dia a todos. Cumprimento os membros da banca, o professor doutor Luís Felipe Serra Cadiz, aqui do IDP, e o professor mestre Gilberto de Oliveira Costa, da UnB, além da minha orientadora, professora mestra Patrícia da Silva Oliveira. Meu nome é Gabriel Queiroz Teles, sou aluno de Ciência da Computação do IDP, e hoje apresento o meu TCC sobre um **Sistema Autônomo de Captura de Objetos por VANTs Utilizando *Visual Servoing***."

---

### Slide 02 — Sumário (`00:35 – 01:00` | `0:25`)
> *[Mostre rapidamente os seis blocos na tela.]*

"A apresentação segue a mesma ordem da monografia. Primeiro, explico o contexto, a questão de pesquisa e as metas na Introdução. Depois, passo pelos conceitos principais na Revisão de Literatura. Em seguida, concentro a maior parte do tempo na Metodologia e nos Resultados. Por fim, trago as Conclusões e as Referências."

---

### Slide 03 — 1. Introdução: Contexto e Barreiras (`01:00 – 01:45` | `0:45`)
> *[Aponte para os desafios à esquerda e para o drone sobre a armadilha à direita.]*

"Este trabalho nasce dentro do **Projeto VTS**, financiado pela FAPDF em parceria com o IDP, a UnB e a Fiocruz Recife, voltado à vigilância do mosquito *Aedes aegypti* com armadilhas entomológicas. Nosso papel é fazer um drone buscar e capturar essa armadilha sozinho.

Só que isso traz barreiras técnicas sérias: a armadilha é um **alvo não cooperativo** — não tem *ArUco*, *AprilTag* nem câmeras externas —, o GPS comum erra por metros, métodos clássicos por cor falham com sombra, e na descida final há atrasos de processamento e o desalinhamento físico entre lente e garra."

---

### Slide 04 — 1. Introdução: Questão de Pesquisa (`01:45 – 02:10` | `0:25`)
> *[Leia com calma a pergunta central destacada na tela e aponte os três pilares embaixo.]*

"Diante dessas barreiras, a nossa **questão de pesquisa** está destacada aqui: **como integrar aprendizado profundo e controle dinâmico para capturar um alvo não cooperativo por VANT, superando variações de iluminação e atrasos de processamento até o engate da garra?** Ela exige juntar visão profunda, estimação robusta e alinhamento preciso."

---

### Slide 05 — 1. Introdução: Hipóteses e Objetivo Geral (`02:10 – 02:45` | `0:35`)
> *[Aponte para H1 e H2 à esquerda e depois para o Objetivo Geral à direita.]*

"Nossa resposta parte de duas **hipóteses**: primeiro (**H1**), combinar **YOLO** com **Filtro de Kalman** e projeção ***Pinhole*** reduz os tremores da detecção e reconstrói a posição 3D; segundo (**H2**), alimentar um **controlador PD** sem termo integral com a velocidade já filtrada evita ultrapassagens por atraso.

Assim, o **objetivo geral** é desenvolver e validar todo esse sistema autônomo de captura sem marcadores usando Gazebo Sim, ArduPilot SITL e ROS 2."

---

### Slide 06 — 1. Introdução: Objetivos Específicos (`02:45 – 03:20` | `0:35`)
> *[Passe os olhos rapidamente pelas sete metas da tabela.]*

"Para comprovar que funcionou, definimos sete **metas quantitativas**: passar de **90%** de precisão no YOLO; rodar acima de **20 FPS**; reduzir ruído no Kalman e aguentar até **4 segundos** de oclusão; reter o alvo **100%** no campo de visão; alinhar o giro abaixo de **1 grau**; pousar com **RMSE de até 8 milímetros**; e superar **60%** de sucesso completo."

---

## Bloco 2: Revisão de Literatura (`03:20 – 09:30`)

### Slide 07 — 2. Revisão: Dinâmica de VANTs e Octoquad X (`03:20 – 03:55` | `0:35`)
> *[Aponte para os eixos roll/pitch/yaw na Fig. 1 e depois para os 8 motores na Fig. 2.]*

"Na revisão teórica, começamos pela dinâmica do drone: um multirrotor tem seis graus de liberdade no espaço, mas só quatro comandos — *roll*, *pitch*, *yaw* e empuxo (Figura 1), sendo um sistema subatuado. Como a armadilha pesa quase cinco quilos, adotamos o arranjo **Octoquad X** da Figura 2, com oito motores em pares coaxiais, ampliando capacidade de carga e segurança."

---

### Slide 08 — 2. Revisão: Fluxograma de Hardware e FCU (`03:55 – 04:30` | `0:35`)
> *[Siga a Fig. 3 de cima para baixo até os motores e o retorno inercial.]*

"Na Figura 3 vemos o controle em duas camadas. No computador auxiliar em ROS 2 roda a malha externa de visão, enviando comandos de velocidade via **MAVLink**. Dentro da caixa pontilhada está a **FCU** (*Flight Control Unit* — a Unidade Controladora de Voo, como a **Pixhawk** com **ArduPilot**): ela lê a IMU e comanda os sinais PWM dos oito motores muito rápido para estabilizar o voo."

---

### Slide 09 — 2. Revisão: Limitações de Outros Detectores (`04:30 – 05:10` | `0:40`)
> *[Percorra os quatro cartões explicando por que métodos alternativos falham no voo autônomo.]*

"Antes de ir ao YOLO, resumimos por que outros detectores não servem para o voo autônomo. A visão clássica — como HSV, SIFT, SURF e HOG — sofre com sol, sombras, janela deslizante lenta e lacuna semântica [5, 6]. O Faster R-CNN, em dois estágios, impõe latência alta inviável em voo [5, 6, 20]. Já o SSD perde alvos pequenos a 20 metros, o CenterNet falha em fundos texturizados [6, 21], e Transformers como ViTs e DETR são pesados demais para computadores embarcados [6, 22]."

---

### Slide 10 — 2. Revisão: Detecção Visual YOLO (`05:10 – 05:40` | `0:30`)
> *[Mostre na Fig. 4 a grade da entrada, as caixas + mapa de classes e a detecção final.]*

"Para enxergar o alvo sem depender de cor fixa nem perder tempo real, recorremos à família **YOLO**. Como ilustra a Figura 4, ela analisa a imagem inteira em uma única passagem — dividindo em grade e prevendo caixas e classes simultaneamente —, entregando alta velocidade. Avaliamos quatro versões compactas (**v8n, v10n, 11n e 26n**), explicadas a seguir."

---

### Slide 11 — 2. Revisão: Diferenças dos 4 Modelos YOLO (`05:40 – 06:25` | `0:45`)
> *[Percorra as quatro linhas da tabela e aponte para os três motivos abaixo.]*

"Aqui está por que escolhemos essas quatro versões *Nano*, todas leves para buscar acima de 20 FPS no drone. O **YOLOv8n** (3,2 M parâmetros) é nossa base *anchor-free*, acompanhando bem o alvo crescendo na descida. O **YOLOv10n** (2,3 M em inferência) elimina o filtro NMS: além de evitar atrasos variáveis, não apaga alças vizinhas quando ficam muito perto na Fase 2. O **YOLO11n** (2,6 M) traz autoatenção espacial para objetos pequenos em fundos complexos. Já o **YOLO26n** (2,4 M) é focado em borda (*edge-first*), sem NMS e com cabeça simplificada para economizar memória."

---

### Slide 12 — 2. Revisão: Fórmulas Matemáticas das Métricas de Avaliação (`06:25 – 07:05` | `0:40`)
> *[Aponte para a coluna esquerda (Eqs. 1–4) e depois para a direita (Eqs. 5–6, critérios COCO e FPS).]*

"Para comparar essas arquiteturas com rigor, usamos as métricas padronizadas por Padilla [30] e Ultralytics [31]. Na Equação 1, o IoU mede a sobreposição entre a caixa predita e o gabarito. Daí calculamos Precisão (Eq. 2), Recall (Eq. 3) e pontuação F1 (Eq. 4). Pela curva Precisão-Recall obtemos a AP (Eq. 5) e a mAP (Eq. 6), avaliando mAP@50, mAP@50–95 para estabilidade do centroide e o FPS pelo inverso da latência."

---

### Slide 13 — 2. Revisão: Fluxograma do Filtro EKF (`07:05 – 07:40` | `0:35`)
> *[Aponte a caixa esquerda (Predição) e a caixa direita (Correção) na Fig. 6.]*

"Mesmo com boas detecções, a caixa do YOLO treme quadro a quadro — o *jitter* — e pode falhar brevemente no voo. Seguindo Barišić [9], o **Filtro de Kalman Estendido** resolve isso pelo ciclo da Figura 6 adaptado de Kim [33]: na **Predição**, à esquerda, ele estima onde o alvo estará; na **Correção**, à direita, corrige com a câmera usando o ganho de Kalman, suavizando a posição e sustentando falhas curtas."

---

### Slide 14 — 2. Revisão: Servovisão IBVS vs. PBVS (`07:40 – 08:15` | `0:35`)
> *[Compare o caminho curvo em (b) com a linha reta em (d) na Fig. 8.]*

"Para guiar o drone após detectar o alvo, existem duas abordagens ilustradas por Hafez [41] na Figura 8. O **IBVS** atua direto em pixels da imagem, gerando curvas indiretas no espaço 3D, como no gráfico (b). Já o **PBVS** — que adotamos — reconstrói a pose métrica em 3D e traça uma linha reta até o alvo (d), bastando restringir a descida junto às bordas do campo de visão."

---

### Slide 15 — 2. Revisão: Modelo Pinhole e Gimbal Nadir (`08:15 – 08:45` | `0:30`)
> *[Aponte na Fig. 9 o ponto $P_c$, o plano da imagem $(u, v)$ e a profundidade $Z_c$.]*

"Para passar de pixels a metros de forma simples, montamos a câmera em um *gimbal* de três eixos olhando reto para o chão — anulando o balanço do drone — e aplicamos o **modelo *Pinhole*** da Figura 9. Por semelhança de triângulos, conhecendo distância focal e profundidade $Z_c$, transformamos qualquer coordenada $(u, v)$ direto em distância real $(X_c, Y_c)$."

---

### Slide 16 — 2. Revisão: Manipulação Aérea e Lacuna (`08:45 – 09:05` | `0:20`)
> *[Mostre as Figs. 11 e 13 no alto e os quatro cartões de lacuna abaixo.]*

"Na manipulação aérea (Figuras 11 e 13), estudos prévios usam garras sob o *frame* mas dependem de laboratório fechado ou sensores RGB-D de curta distância. A **lacuna** que este TCC preenche é operar com **câmera monocular comum**, guiando de **20 metros até a escala milimétrica** sem marcadores."

---

### Slide 17 — 2. Revisão: Trabalhos Correlatos (Tabela 1) (`09:05 – 09:30` | `0:25`)
> *[Percorra rapidamente as linhas da Tabela 1 destacando a linha verde final.]*

"A **Tabela 1** resume essa comparação: Thomas [47] exige câmeras externas MOCAP; Bauer [46] e Ubellacker [45] atuam a curta distância com RGB-D ou garra macia; Barišić [9] e Vidal [35] não executam pouso com alinhamento fino; e controladores recentes [1, 4, 36, 37] não unificam troca de fases e *offset* como o nosso sistema."

---

## Bloco 3: Metodologia *(Ênfase Principal)* (`09:30 – 18:30`)

> *[Checkpoint: iniciar a Metodologia por volta de `09:30`.]*

### Slide 18 — 3. Metodologia: Fluxograma Multi-Taxa (Fig. 16) (`09:30 – 10:35` | `1:05`)
> *[Siga com a mão a Fig. 16: percepção no alto → Fases 1, 2 e 3 no meio → PD e ponte MAVLink até o Gazebo.]*

"Agora entramos no coração do sistema: a **Figura 16** mostra a arquitetura fechada operando em três frequências coordenadas. Embaixo, o simulador **Gazebo** calcula física e contato a **1000 Hz**, e o piloto automático **ArduPilot** controla atitude e motores a **400 Hz**.

Aqui em cima, em **ROS 2** a **20 Hz**, a câmera envia quadros para o YOLO, a projeção *Pinhole* transforma pixels em metros e o EKF filtra os estados. No meio, conforme a altitude cai, atuam **três fases** — funil macro (F1), alinhamento de giro e *offset* (F2), e ajuste milimétrico no aro central (F3) — enviando comandos via **ponte MAVLink**."

---

### Slide 19 — 3. Metodologia: Drone Octocóptero X8 e Gimbal (`10:35 – 11:10` | `0:35`)
> *[Aponte para o modelo CAD do drone na Fig. 18 e os três cartões à direita.]*

"Para garantir realismo físico no simulador, modelamos em CAD no SOLIDWORKS o **octocóptero X8** da Figura 18, com **6,700 kg** e matrizes de inércia fiéis. Os oito motores T-Motor KV160 foram calibrados contra dados reais com menos de **1,5%** de erro, levando embaixo o *gimbal* SIYI A8 apontado a **−90° nadir** em Full HD a 20 FPS."

---

### Slide 20 — 3. Metodologia: Armadilha VTS (`11:10 – 11:45` | `0:35`)
> *[Mostre o cilindro na Fig. 20 e depois o triângulo de +93,37° na Fig. 21.]*

"Do outro lado está o nosso alvo não cooperativo (Figuras 20 e 21): a **armadilha VTS** foi modelada como corpo solto de **4,812 kg** com atrito $\mu = 1{,}0$ no solo, **255 mm** de diâmetro e **317 mm** de altura. Na vista de cima à direita, reparem que as três alças de encaixe ficam torcidas em **+93,37°** — exigindo alinhamento angular exato antes do pouso."

---

### Slide 21 — 3. Metodologia: Offset Câmera–Garra (+42,16 mm) (`11:45 – 12:35` | `0:50`)
> *[Mostre a vista inferior na Fig. 19 e as Equações 16, 20 e 21.]*

"Olhando o drone por baixo na Figura 19, aparece um detalhe mecânico decisivo: a lente da câmera e o centro da garra ficam separados por **42,16 milímetros**. Se centralizássemos a tampa na imagem, a garra bateria errada em mais de quatro centímetros.

Resolvemos no *software* sem mexer no *hardware*: dividindo 42,16 mm pelos 255 mm da tampa, obtemos a razão fixa de **16,53%** da **Equação 16**. Assim, na Fase 2 (**Equação 20**) e com ajuste residual na Fase 3 (**Equação 21**), deslocamos o ponto de mira na imagem."

---

### Slide 22 — 3. Metodologia: Três Fases Visuais e Datasets (`12:35 – 13:35` | `1:00`)
> *[Passe pelas três colunas da Fig. 23 da esquerda para a direita.]*

"Como o alvo muda muito entre 20 metros e 20 centímetros, dividimos a percepção em **três fases** com **2.204 imagens** rotuladas no simulador. Na **Fase 1** (20 a 2 m), usamos **1.258 imagens** da armadilha inteira. Na **Fase 2** (2 m a 35 cm), são **546 imagens** em hélice para enxergar as **três alças** e calcular a guinada.

E criamos a **Fase 3** abaixo de 35 cm por dois motivos práticos: perto demais a tampa ultrapassa 1.080 pixels e corta nas bordas, e o drone faz sombra sobre as alças. Com **400 imagens**, passamos a mirar só o **aro central** de 72 por 72 mm."

---

### Slide 23 — 3. Metodologia: Filtros EKF (`XY` e `S¹`) (`13:35 – 14:30` | `0:55`)
> *[Mostre os dois cartões superiores e depois as telas ao vivo do OpenCV abaixo.]*

"Todo dado do YOLO passa por dois filtros EKF a **20 Hz**. O **`FiltroAlvoEKF`** trabalha já em metros depois do *Pinhole*, suavizando posição e estimando velocidades tanto para a tampa quanto para as três alças, acelerando a resposta quando entra na Fase 3.

Já o **`FiltroAnguloEKF`** opera no espaço circular contínuo ($S^1$): ele sempre escolhe o menor caminho entre +180° e −180° sem dar voltas extras. Em sombras nas Fases 2 e 3, sustenta a previsão por até **4,0 segundos** antes de travar em segurança, como vemos nas telas ao vivo abaixo."

---

### Slide 24 — 3. Metodologia: Pinhole 3D e Histerese Visual (`14:30 – 15:02` | `0:32`)
> *[Aponte as Eqs. 17–18 à esquerda e a Eq. 19 + histerese 40%/60% à direita.]*

"Aqui detalhamos a conversão métrica e a proteção de câmera. Pelas **Equações 17 e 18**, o modelo *Pinhole* converte pixel em erro métrico descontando os 317 mm da armadilha nas Fases 2 e 3 para obter a distância real até a tampa.

À direita, para não perder o alvo na Fase 1, usamos a **frenagem da Equação 19** junto à **histerese visual**: se passar de **60%** da tela, pausa a descida até recentrar dentro de **40%**."

---

### Slide 25 — 3. Metodologia: Controlador PD e Tabela 2 (`15:02 – 15:35` | `0:33`)
> *[Mostre a Eq. 22 à esquerda e destaque a última linha verde da Tabela 2 à direita.]*

"Os erros filtrados entram no **controlador PD em cascata da Equação 22**, sem termo integral, aproveitando a velocidade limpa do EKF para amortecer sem ultrapassagens (*overshoot*). Na **Tabela 2**, a velocidade máxima reduz gradualmente de **1,50 m/s** no alto até **3,5 cm/s** na ancoragem a 20 cm, exigindo erro máximo de **5 mm por 2,5 segundos** antes do *blind drop*."

---

### Slide 26 — 3. Metodologia: Fluxograma da Máquina de Estados (`15:35 – 16:35` | `1:00`)
> *[Percorra as três colunas da Fig. 27 ampliada: início à esquerda, visão no meio e contingências à direita.]*

"Quem coordena essas transições é a **Máquina de Estados Finitos** da Figura 27. À esquerda, nos **Estados 0 a 2**, o drone decola entre **16 e 20 m**, vai até um GPS com erro proposital de **1 a 4,5 m** e parte de guinada aleatória.

No centro, o **Estado 3** desce na Fase 1 até 2 metros; no **Estado 4**, tiramos o YOLO26n da GPU e carregamos o YOLOv10n para manter os 20 Hz leves; o **Estado 5** alinha as alças a 1,50 m (< 1° por 0,30 s); o **Estado 6** desce com *offset*, troca ao aro a 35 cm, ancora a 20 cm e faz o pouso cego até o **Estado 7**. À direita ficam as três proteções."

---

### Slide 27 — 3. Metodologia: Busca Ativa 3D e Contingências (`16:35 – 17:20` | `0:45`)
> *[Mostre a trajetória 3D na Fig. 28a e os degraus Y → X → Z na Fig. 28b.]*

"Detalhando essas proteções: se perder o alvo na Fase 1, o drone paira 2,5 s e inicia a **Busca Ativa 3D** das Figuras 28a e 28b — um ciclo simétrico de **18 segundos** varrendo esquerda e direita em **Y** (0–6 s), frente e trás em **X** (6–12 s) e altura em **Z** (12–18 s) para ampliar a visão. Na Fase 2, faltando alças por mais de 3 s, gira a 0,25 rad/s; em oclusão acima de 4 s, reseta o EKF."

---

### Slide 28 — 3. Metodologia: Protocolo Experimental (Tab. 3) (`17:20 – 17:55` | `0:35`)
> *[Passe os olhos pelos 5 ensaios da Tabela 3 e nos 4 sorteios de Monte Carlo.]*

"A **Tabela 3** organiza os **cinco ensaios** para testar os sete objetivos: o Ensaio 1 compara as redes YOLO; o Ensaio 2 testa o EKF em 50 simulações e em um voo com bloqueio no Gazebo; e os Ensaios 3, 4 e 5 medem campo de visão, guinada e pouso em **60 missões de Monte Carlo** com altura, erro GPS e giro sorteados, aferidos pós-desarme na física ODE."

---

### Slide 29 — 3. Metodologia: Perfil Temporal de Voo (Fig. 29) (`17:55 – 18:30` | `0:35`)
> *[Acompanhe na Fig. 29 a altitude azul e a convergência a zero dos erros roxo e verde.]*

"Fechando a Metodologia, a **Figura 29** ilustra uma missão nominal completa no tempo: em azul, a descida rápida da Fase 1 até 2 metros com o erro posicional verde já convergindo; depois o primeiro patamar a 1,50 m levando o erro roxo de guinada para perto de zero; e o patamar final a 20 cm travando o ajuste milimétrico antes do *blind drop*."

---

## Bloco 4: Resultados e Discussão *(Ênfase Principal)* (`18:30 – 25:35`)

> *[Checkpoint: iniciar os Resultados por volta de `18:30`.]*

### Slide 30 — 4. Resultados (Ensaio 1): Seleção Numérica YOLO (`18:30 – 19:10` | `0:40`)
> *[Destaque as três linhas verdes da tabela e os três cartões vencedores embaixo.]*

"Entrando nos Resultados, o **Ensaio 1** avaliou as quatro arquiteturas imagem por imagem nas três fases (Tabelas 7 a 9), confirmando na prática o que vimos no Slide 11. Todas superaram **99,2%** de mAP@50 e **20 FPS**: na **Fase 1**, venceu o **YOLO26n** com **51,8 FPS** (19,3 ms) e melhor fidelidade (**75,68%** mAP@50–95); nas **Fases 2 e 3**, venceu o **YOLOv10n** (**89,08%** e **99,50%**, a 44,6 e 28,6 FPS), pois sua inferência sem NMS preserva alças vizinhas."

---

### Slide 31 — 4. Resultados (Ensaio 1): Predições Visuais (Fig. 33) (`19:10 – 19:40` | `0:30`)
> *[Aponte de cima para baixo as três faixas ampliadas da Fig. 33.]*

"Aqui na **Figura 33** ampliada vemos os detectores selecionados funcionando na prática: em cima, o **YOLO26n** detecta a armadilha mesmo distante e sob sombra; no meio, o **YOLOv10n** separa perfeitamente a tampa e as três alças muito próximas sem supressão indevida; e embaixo, o **YOLOv10n** mantém o aro central firme com pontuação 0,9–1,0 sob sombra intensa."

---

### Slide 32 — 4. Resultados (Ensaio 1): Curvas de Aprendizagem (`19:40 – 20:20` | `0:40`)
> *[Mostre a convergência antes da 50ª época nas Figs. 30 e 31.]*

"As curvas das Figuras 30 e 31 confirmam treinamento rápido e estável nas 150 épocas da Fase 1 e 300 épocas da Fase 2 — valendo também para a Fase 3 em 200 épocas. Antes da 50ª época o mAP@50 já encosta em 99,5%, e os erros de validação acompanham os de treino sem *overfitting*. Os **Objetivos Específicos 1 e 2** foram totalmente cumpridos."

---

### Slide 33 — 4. Resultados (Ensaio 2): Estatística do EKF (`20:20 – 20:55` | `0:35`)
> *[Destaque os três KPIs no topo e as linhas destacadas da Tabela 10.]*

"No **Ensaio 2** (**Objetivo 3**), as **50 simulações estatísticas** da Tabela 10 mostram que o EKF reduziu pela metade as oscilações: **−51,98%** no *jitter* horizontal e **−52,23%** no ruído angular, superando a meta de 40%. Mesmo em bloqueios totais de **4,0 segundos**, a deriva média foi de **127,55 mm** (bem abaixo de 250 mm), com **100%** de *reset* seguro."

---

### Slide 34 — 4. Resultados (Ensaio 2): Oclusão no Gazebo (Fig. 34) (`20:55 – 21:30` | `0:35`)
> *[Aponte a faixa amarela de oclusão na Fig. 34a e a continuidade em ±180° na Fig. 34c.]*

"Validamos também em voo integrado no Gazebo desligando a detecção de propósito por **3,76 segundos** entre 1,29 m e 0,88 m. O EKF cortou o tremor em **85,0%** na posição e **91,2%** no giro, desviou só **12,53 mm** no escuro e pousou com **1,75 mm** de erro — cruzando ±180° na Figura 34c sem nenhum salto angular."

---

### Slide 35 — 4. Resultados (Ensaio 3): Histerese Visual (Fig. 35) (`21:30 – 22:10` | `0:40`)
> *[Aponte o fluxo verde 40% vs. vermelho 60% na Fig. 35 e os 3 KPIs à direita.]*

"No **Ensaio 3** (**Objetivo 4**), avaliamos a **histerese visual** da Figura 35 nos **60 voos completos** no Gazebo. Como a frenagem da Fase 1 deixou o controlador centralizar o alvo com folga — na média de apenas **29,1%** do centro, longe do limite de 40% — o sistema manteve **100,0% de permanência no FOV** e registrou **zero bloqueios de descida por voo**."

---

### Slide 36 — 4. Resultados (Ensaio 4): Alinhamento de Guinada (`22:10 – 22:50` | `0:40`)
> *[Aponte para as alças $P_0, P_1, P_2$ na Fig. 25 e para os valores da Tabela 11.]*

"No **Ensaio 4** (**Objetivo 5**), avaliamos o alinhamento de guinada a **1,50 m** usando o triângulo das três alças $P_0, P_1, P_2$ mostrado na Figura 25. Mesmo iniciando cada voo em ângulo aleatório entre 0° e 360°, a Tabela 11 confirma erro médio absoluto de apenas **0,46° ± 0,54°** com convergência abaixo de 1° em **100% das 60 missões**."

---

### Slide 37 — 4. Resultados (Ensaio 5): Monte Carlo (`N = 60`) (`22:50 – 23:55` | `1:05`)
> *[Mostre os 4 cartões no alto, as Eqs. 30–31 na Fig. 36 e os 46 pontos verdes na Fig. 37.]*

"No **Ensaio 5**, testamos a missão completa do início ao desarme em **60 voos aleatórios de Monte Carlo**. Alcançamos **76,7% de sucesso real** — foram **46 acoplamentos bem-sucedidos em 60**, superando com folga a meta de 60% do **Objetivo 7**.

Em precisão (**Objetivo 6**), o **RMSE terminal pós-pouso foi de 5,92 milímetros**, bem abaixo do limite de **8,00 mm**, partindo de **3,33 mm** em voo a 20 cm. Pelas **Equações 30 e 31**, a média simples passou de **3,13 mm** no ar para **5,25 mm** no solo, e a **Figura 37** mostra os **46 pontos verdes** dentro do raio de tolerância."

---

### Slide 38 — 4. Resultados (Ensaio 5): Efeito Solo e Desvios (`23:55 – 24:45` | `0:50`)
> *[Explique os +2,1 mm entre o voo parado e o chão apontando o encaixe na Fig. 38.]*

"Investigamos então por que a média subiu **2,1 mm** entre o pairar a 20 cm e o desarme no chão, gerando **14 desvios** entre 8,1 e 11,04 mm. A causa combina o **efeito solo** [50] — o vento das oito hélices bate na tampa sólida abaixo de 25 cm e empurra levemente o drone — com pequenos escorregamentos mecânicos no contato. Como modelamos uma garra rígida sem complacência passiva, o critério estrito de 8 mm reprovou qualquer toque fora do raio; já a duração média de **111,1 s** priorizou segurança antes do pouso."

---

### Slide 39 — 4. Resultados: Síntese dos Objetivos (Tabela 13) (`24:45 – 25:10` | `0:25`)
> *[Passe o olhar pelos sete "Atendido" verdes da Tabela 13.]*

"A **Tabela 13** fecha a validação experimental com clareza: **todos os sete objetivos específicos foram plenamente atendidos**, desde acurácia acima de 99,2% e taxa até 51,8 FPS até retenção integral no FOV, alinhamento de 0,46° e RMSE de 5,92 mm."

---

### Slide 40 — 4. Resultados: Comparação Bibliográfica (`25:10 – 25:35` | `0:25`)
> *[Aponte os três blocos comparativos e a síntese verde no fundo.]*

"Confrontando com a literatura: subimos dos 20 FPS de Barišić [9] para até **51,8 FPS** com EKF $S^1$ robusto a 4 s de oclusão; baixamos desvios de dezenas de milímetros em Vidal [35] e Lopez-Franco [36] para **5,92 mm de RMSE**; e superamos dependência de MOCAP [47] e sensores curtos [46] operando desde 20 m com câmera única."

---

## Bloco 5: Conclusão e Encerramento (`25:35 – 28:00`)

> *[Checkpoint: iniciar a Conclusão por volta de `25:35`.]*

### Slide 41 — 5. Conclusão: Síntese e Contribuições (`25:35 – 26:25` | `0:50`)
> *[Olhe diretamente para a banca ao resumir as conquistas.]*

"Concluindo, o **objetivo geral foi plenamente alcançado**: validamos em simulação realista um sistema PBVS capaz de levar o octocóptero X8 de 20 metros de altura até o acoplamento milimétrico sem marcadores fiduciais.

Deixamos **cinco contribuições práticas**: percepção em três fases; compensação matemática do *offset* de 42,16 mm; controle PD sem termo integral com velocidades suaves do Kalman; histerese visual de 40%/60% com perda zero no FOV; e um protocolo reproduzível de 60 voos Monte Carlo no Gazebo + ArduPilot."

---

### Slide 42 — 5. Conclusão: Limitações da Pesquisa (`26:25 – 26:55` | `0:30`)
> *[Apresente com transparência os quatro cartões de limitação.]*

"Com transparência científica, destacamos quatro **limitações**: tudo foi validado em simulação com luz constante, sem rajadas de vento ou reflexos; o EKF assume velocidade constante nas oclusões sem usar aceleração da IMU; a garra modelada é rígida e a Fase 2 exige ver as três alças; e os treinos usaram imagens diurnas medidas em GPU de bancada."

---

### Slide 43 — 5. Conclusão: Trabalhos Futuros (`26:55 – 27:25` | `0:30`)
> *[Percorra os cinco próximos passos numerados na tela.]*

"Para dar sequência no **Projeto VTS**, propomos cinco frentes: embarcar em **Jetson Orin** com TensorRT INT8 [51] e fotos reais com *Domain Randomization* [52]; fundir câmera e IMU via VIO/MSCKF [53]; adotar garra complacente tolerante a ±15 mm com estimação 6D [13, 45]; testar controle robusto SMC ou MPC contra o efeito solo [1, 37] e histerese adaptativa [10]; e integrar visão estéreo ou infravermelha."

---

### Slides 44, 45 e 46 — Referências Bibliográficas (`27:25 – 27:40` | `0:15`)
> *[Mostre brevemente as três lâminas finais de referências para registro.]*

*(Slide 44)* "Aqui e nos dois slides seguintes constam em padrão IEEE todas as 50 referências citadas ao longo da apresentação, mantendo a mesma numeração da monografia." *(Avançar pelos Slides 45 e 46 até o Slide 47).*

---

### Slide 47 — Encerramento (`27:40 – 28:00` | `0:20`)
> *[Agradeça e fique à disposição da banca.]*

"Muito obrigado à minha orientadora, professora Patrícia, aos professores da banca, Luís Felipe e Gilberto, e a toda a equipe do Projeto VTS e do IDP pela atenção. Fico à disposição para as perguntas da banca."

---

## Notas para Google Slides e Ensaio
- **Upload no Google Slides:** Envie [Apresentacao_TCC_Gabriel_Teles.pptx](file:///home/gabriel/Projetos/Projeto-de-Pesquisa-1-IDP/Apresentacao/Apresentacao_TCC_Gabriel_Teles.pptx) no Google Drive $\to$ **Abrir com Google Apresentações** $\to$ **Arquivo $\to$ Salvar como Apresentações Google**.
- **Folga de Tempo:** Este roteiro soma **28 min 00 s** planejados nos 47 slides, deixando **2 minutos de folga** dentro do teto de **30 minutos** para avançar cada lâmina com tranquilidade e apontar os detalhes visuais para a banca.
