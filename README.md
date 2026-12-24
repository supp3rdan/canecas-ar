# canecas-ar

**Acesse:** https://supp3rdan.github.io/canecas-ar/

Realidade aumentada no navegador: aponte a câmera para a logo da Arthorius Rock Band e o cartaz de 11 anos aparece por cima dela, com caricaturas dos cinco músicos tocando e uma faixa de parabéns. Só arquivos estáticos, sem servidor e sem etapa de build.

## Publicar no GitHub Pages

1. Em **Settings > Pages**, escolha **Deploy from a branch**, `main`, `/ (root)`.
2. Abra o endereço no celular e toque em **Abrir a câmera**. A câmera exige HTTPS, que o Pages já oferece.

## Personalizar

- **Cartaz:** substitua `cartaz.webp` (se usar outro formato, ajuste o nome em `IMAGEM`).
- **Transparência do fundo, texto da faixa, tamanho da imagem, tempo na tela depois que a logo sai, logo e botões de teste:** bloco `CONFIGURAÇÃO` em `index.html`.
- **Tema de Natal:** `NATAL = true` ou `false` no mesmo bloco.

## Arquivos

- `index.html`: tela, câmera e posicionamento da imagem
- `rastreador.js`: reconhecimento e acompanhamento da logo
- `jsfeat.js`: biblioteca de visão computacional [jsfeat](https://github.com/inspirit/jsfeat) 0.0.8, licença MIT
- `logo.jpg` e `logo-caneca.jpg`: versões da logo que o app reconhece (a plana e a impressa na caneca)
- `integrantes/`: caricaturas da banda, com os braços separados para a animação (`natal/` tem a versão natalina)
