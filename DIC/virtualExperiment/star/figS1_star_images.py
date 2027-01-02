"""Figure S1 of the supplementary material: imposed star displacement, camera-model texture and profiles
(run in this folder: python figS1_star_images.py -> FigS1_star_images.png/pdf)."""
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import camera_model as cm
plt.rcParams.update({'font.size':8,'font.family':'DejaVu Sans','axes.linewidth':0.6})
H,W,Y0=501,2000,250.0
# (a) imposed displacement
xs=np.arange(W); ys=np.arange(H)
X,Y=np.meshgrid(xs,ys)
_,v=cm.star_field('star1',y0=Y0,amplitude=0.5)(X.astype(float),Y.astype(float))
# (b) texture crop + deformed crop rendered with the camera model (calibrated texture)
sc=cm.make_scene(200,200,S=4,density=0.06,speckle_sigma=1.0,psf_sigma=0.5,seed=2026,grey=(44.4,164.4))
ref=cm.sensor(cm.render(sc),1.0,0.029,bits=8,seed=1)
fig=plt.figure(figsize=(6.3,3.6))
gs=fig.add_gridspec(2,3,width_ratios=[1,1,1],height_ratios=[1.05,1],hspace=0.6,wspace=0.35)
ax=fig.add_subplot(gs[0,:])
im=ax.imshow(v,cmap='RdBu_r',vmin=-0.5,vmax=0.5,aspect='auto',extent=[0,W,H,0])
ax.set_xlabel('x (px)'); ax.set_ylabel('y (px)')
cb=fig.colorbar(im,ax=ax,pad=0.01,fraction=0.03); cb.set_label('v (px)')
sec=ax.secondary_xaxis('top',functions=(lambda x:10+0.07*(x+1),lambda p:(p-10)/0.07-1))
sec.set_xlabel('period (px)')
ax.text(-0.07,1.25,'(a)',transform=ax.transAxes,fontsize=9)
ax2=fig.add_subplot(gs[1,0])
ax2.imshow(ref[25:175,25:175],cmap='gray',vmin=0,vmax=255)
ax2.set_xticks([]);ax2.set_yticks([]); ax2.set_title('texture, 150 × 150 px',fontsize=8)
ax2.text(-0.25,1.2,'(b)',transform=ax2.transAxes,fontsize=9)
ax3=fig.add_subplot(gs[1,1])
for x0,c in [(100,'#1f4e9e'),(1000,'#3c8dd8'),(1900,'#93c0ea')]:
    ax3.plot(ys,v[:,x0],color=c,lw=1,label='x = %d px (period %.0f px)'%(x0,cm.star_period(x0)))
ax3.set_xlim(200,300); ax3.set_xlabel('y (px)'); ax3.set_ylabel('v (px)')
ax3.legend(frameon=False,fontsize=6.5,loc='upper left',bbox_to_anchor=(1.02,1.0))
ax3.text(-0.2,1.2,'(c)',transform=ax3.transAxes,fontsize=9)
for a in (ax3,): a.spines[['top','right']].set_visible(False)
fig.savefig('FigS1_star_images.png',dpi=300,bbox_inches='tight'); fig.savefig('FigS1_star_images.pdf',bbox_inches='tight')
print(ref.mean(), ref.min(), ref.max())
