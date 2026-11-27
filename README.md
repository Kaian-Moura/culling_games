# Projeto Culling Games (cg)

## Kaian Santos Moura t16 g01

Este documento fornece um tutorial sobre como construir, executar e interagir
com o projeto Culling Games ROS 2.

## 1. Construindo o Workspace

Antes de executar qualquer parte do projeto, você precisa construir os pacotes.
Navegue até a raiz do workspace e execute:

```bash
colcon build
```

Este comando irá compilar todos os pacotes (`cg`, `cg_interfaces`, `cg_teleop`).
Lembre-se de "source" o workspace em qualquer novo terminal que você abrir:

```bash
source install/setup.bash
```

## 2. Executando o Jogo

O jogo principal é uma janela Pygame que exibe o labirinto e o movimento do
robô.

Para iniciar o jogo, execute o seguinte comando em um terminal:

```bash
ros2 run cg maze
```

### Opções de Carregamento do Labirinto

Você pode especificar como o labirinto é carregado usando argumentos adicionais:

*   **Carregar um Labirinto Aleatório (Padrão):** Se nenhum argumento for fornecido, o jogo selecionará um labirinto aleatório do diretório `src/cg/maps`.
    ```bash
    ros2 run cg maze
    ```
*   **Carregar um Labirinto Específico:** Para carregar um labirinto pelo nome do arquivo (por exemplo, `test.csv`):
    ```bash
    ros2 run cg maze -- --map test.csv
    ```
*   **Gerar um Novo Labirinto:** Para gerar um novo labirinto aleatório e usá-lo imediatamente (esta opção tem precedência sobre `--map`):
    ```bash
    ros2 run cg maze -- --generate
    ```

## 3. Controlando o Robô

Existem duas maneiras de controlar o robô: usando o nó de teleoperação fornecido
ou enviando chamadas de serviço.

### Método A: Usando o Nó de Teleoperação por Teclado

Esta é a maneira mais fácil de jogar.

1.  Em um **terminal separado** (enquanto o comando `ros2 run cg maze` ainda
    estiver em execução), inicie o nó de teleoperação:
    ```bash
    ros2 run cg_teleop teleop_keyboard
    ```
2.  O terminal exibirá as teclas de atalho. Use as seguintes teclas neste
    terminal para mover o robô na janela do jogo:
    *   **Cima:** `w`, `k`, ou a tecla Seta para Cima
    *   **Baixo:** `s`, `j`, ou a tecla Seta para Baixo
    *   **Esquerda:** `a`, `h`, ou a tecla Seta para Esquerda
    *   **Direita:** `d`, `l`, ou a tecla Seta para Direita

### Método B: Enviando Chamadas de Serviço Manuais

Você também pode enviar comandos de movimento individuais usando o serviço
`/move_command`. Isso é útil para scripts ou depuração.

Para mover o robô um passo, use o comando `ros2 service call`. Por exemplo, para
mover para cima:

```bash
ros2 service call /move_command cg_interfaces/srv/MoveCmd "{direction: 'up'}"
```

Substitua `'up'` por `'down'`, `'left'` ou `'right'` para outras direções.

## 4. Sensoriamento do Ambiente

O robô publica continuamente seus arredores imediatos em um tópico. Isso simula
dados de sensores, mostrando o que está nas 8 células adjacentes (incluindo
diagonais).

*   **Tópico:** `/culling_games/robot_sensors`
*   **Tipo de Mensagem:** `cg_interfaces/msg/RobotSensors`

Para ver esses dados em tempo real, abra um novo terminal e execute:

```bash
ros2 topic echo /culling_games/robot_sensors
```

Você verá um fluxo de mensagens mostrando o que está nas células `up`, `down`,
`left`, `right`, `up_left`, etc., em relação ao robô.

## 5. Reiniciando o Jogo

O serviço `/reset` permite reiniciar o tabuleiro do jogo. Ele suporta dois
modos.

### Reiniciando o Labirinto Atual

Se você quiser tentar o *mesmo* labirinto novamente desde o início.

*   **Com Teleoperação:** Pressione a tecla `r` no terminal `cg_teleop`.
*   **Comando Manual:**
    ```bash
    ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"
    ```

### Carregando um Novo Labirinto Aleatório

Se você quiser um novo desafio com um labirinto novo e selecionado
aleatoriamente.

*   **Com Teleoperação:** Pressione a tecla `n` no terminal `cg_teleop`.
*   **Comando Manual:**
    ```bash
    ros2 service call /reset cg_interfaces/srv/Reset "{is_random: true}"
    ```
A resposta do serviço informará o nome do arquivo do novo labirinto que foi
carregado.

## 6. Obtendo os Dados Completos do Labirinto

Se você quiser obter o layout de todo o labirinto atual (por exemplo, para
construir um mapa externo), você pode usar o serviço `/get_map`.

```bash
ros2 service call /get_map cg_interfaces/srv/GetMap
```

Isso retornará uma representação "achatada" da grade do labirinto e suas
dimensões.

## 7. Ponderada: rota ótima e comprovação pelo mapeamento

A solução tem duas etapas, feitas no **mesmo labirinto** e a partir da mesma posição inicial:

1. **Rota com mapa:** o nó obtém a grade completa pelo serviço `/get_map`, usa busca em largura (BFS) para encontrar a rota com o menor número de movimentos e executa essa rota. O resultado fica em `rota_otima.json`.
2. **Mapeamento e comprovação:** depois de reiniciar o mesmo labirinto, o nó constrói um mapa a partir do tópico de sensores e explora fronteiras. Nesta etapa, `/get_map` fornece apenas a posição inicial e as dimensões; paredes e alvo da resposta não são usados para mapear ou escolher movimentos. O nó calcula uma rota a partir do mapa observado e a compara à rota da etapa 1. Quando são idênticas, retorna ao início e executa a rota reconstruída. O arquivo `comprovacao_mapa.json` registra o mapa, ambas as rotas, o trajeto e `rotas_iguais`.

A exploração **não entra no alvo antes da comprovação**, pois o simulador encerra a partida ao alcançá-lo. O mapa pode conter células desconhecidas (`?`): a condição de término é ter informações suficientes para reconstruir e executar a rota ótima, não descobrir todas as células. A referência da parte 1 é usada na comparação e na condição de término, não para escolher fronteiras. Para funcionar, execute as duas etapas no mesmo mapa, sem mover o robô manualmente durante cada etapa.

### Como executar

É necessário ter ROS 2, `colcon`, `pygame` e uma interface gráfica. No Ubuntu, se necessário, instale o Pygame com `sudo apt install python3-pygame`. Na raiz do projeto:

```bash
source /opt/ros/jazzy/setup.bash  # troque jazzy pela distribuição instalada
colcon build
source install/setup.bash
```

Em um terminal, inicie um mapa específico:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run cg maze --map 10.csv
```

Em outro terminal, a partir da raiz do projeto, execute a etapa 1 e aguarde o robô chegar ao alvo:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run cg_teleop desafio --ros-args -p etapa:=rota
```

Reinicie **o mesmo mapa** e aguarde o serviço terminar:

```bash
ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"
```

Agora execute a etapa 2 no mesmo diretório, para que ela encontre `rota_otima.json`:

```bash
ros2 run cg_teleop desafio --ros-args -p etapa:=mapeamento
```

Ao final, consulte `comprovacao_mapa.json`: `rota_parte_1` e `rota_calculada_no_mapa` devem ser iguais, e `trajeto_reproducao` registra o movimento real desde o retorno ao início até o alvo. Os dois arquivos são resultados locais, gerados a cada execução. É possível alterar seus caminhos com os parâmetros ROS `rota_file` e `mapa_file`. Há também um exemplo registrado no simulador em [`evidencias/`](evidencias/): no mapa `10.csv`, a rota ótima e sua reprodução têm 48 passos, de `(1, 1)` a `(14, 14)`.

Use o mesmo `ROS_DOMAIN_ID` nos dois terminais e evite outros simuladores nesse domínio, pois eles expõem os mesmos serviços e tópico. Leituras não têm timestamp ou posição: após movimentos o nó espera brevemente uma nova leitura; isso é uma aproximação adequada ao simulador, não uma solução geral de sincronização para robôs reais.

Para executar os testes do planejamento e da reprodução em todos os mapas:

```bash
PYTHONPATH=src/cg_teleop python3 -m unittest discover -s src/cg_teleop/test -v
```

Consulte o [guia de estudo](GUIA_DE_ESTUDO.md) para entender as decisões, posição, pose e odometria. O comando anterior `ros2 run cg_teleop navigate` permanece disponível para a exploração simples, mas não executa a comprovação exigida pelas duas etapas.
